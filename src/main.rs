mod models;

use crate::models::{BjtProfile, CircuitTopology, HeatSinkProfile, Material};
use eframe::egui;
use egui_plot::{Line, Plot, PlotPoints};
use std::time::Instant;

pub struct ThermalApp {
    // Control switches
    pub sim_running: bool,
    // Electrical input parameters
    pub v_ce: f32,         // Collector-Emitter Voltage (V) - determines power drop
    pub v_be: f32,         // Base-Emitter Voltage (V) - controls the exponential curve
    pub ambient_temp: f32, // Surrounding temperature (°C)

    // Component configurations
    pub selected_bjt: BjtProfile,
    pub custom_bjt: BjtProfile,
    pub circuit_topology: CircuitTopology,
    pub thermal_profile: crate::models::MultiStageCauerModel,
    pub is_custom_mode: bool,
    pub heat_sink: HeatSinkProfile,

    // Real-time calculated state variables
    pub current_dynamic: f32, // The resulting I_C calculated by Ebers-Moll
    pub junction_temp: f32,   // Silicon die temperature (°C)
    pub sink_temp: f32,       // Heat-sink body temperature (°C)
    pub accumulator: f32,
    pub history_temp: Vec<[f64; 2]>,
    pub history_current: Vec<[f64; 2]>,
    pub node_temperatures: Vec<f32>,
    pub start_time: Option<Instant>,
    pub last_update: Instant,
    pub is_destroyed: bool,
}

impl Default for ThermalApp {
    fn default() -> Self {
        Self {
            sim_running: false,
            circuit_topology: CircuitTopology::RawVoltageSource,
            accumulator: 0.0,

            // Nominal operating point defaults (BJT fully active but safe initially)
            v_ce: 12.0, // Acts as the collector emitter voltage for rawVoltageSource topology and as the positive rail common collector voltage Vcc in the collector load topology.
            v_be: 0.65, // Classic silicon turn-on voltage threshold. Acts as the base emitter voltage in rawVoltageSource topology and as voltage at the base in the emitter ballast topology.
            ambient_temp: 25.0,

            // Initializing the two BJT variants
            selected_bjt: BjtProfile::classic_2n3055(),
            custom_bjt: BjtProfile::custom(),
            thermal_profile: crate::models::MultiStageCauerModel::typical_power_bjt(),
            is_custom_mode: false,

            // Default physical dimensions for the thermal network
            heat_sink: HeatSinkProfile {
                material: Material::Aluminum,
                mass_grams: 80.0,
                surface_area_cm2: 150.0,
                r_th_sa: 2.2, // Passive extrusion rating
            },

            // Initial physical states before simulation steps kick off
            current_dynamic: 0.0,
            junction_temp: 25.0, // Starts at thermal equilibrium with ambient air
            sink_temp: 25.0,
            node_temperatures: vec![25.0; 4],
            history_temp: Vec::new(),
            history_current: Vec::new(),
            start_time: None,
            last_update: Instant::now(),
            is_destroyed: false,
        }
    }
}

impl ThermalApp {
    fn reset_simulation(&mut self) {
        self.junction_temp = self.ambient_temp;
        self.sink_temp = self.ambient_temp;
        self.node_temperatures = vec![self.ambient_temp; 4];
        self.current_dynamic = 0.0;
        self.history_temp.clear();
        self.history_current.clear();
        self.is_destroyed = false;
        self.accumulator = 0.0;
        if self.sim_running {
            self.start_time = Some(Instant::now());
        } else {
            self.start_time = None;
        }
    }
}

impl eframe::App for ThermalApp {
    // Physics updates in the dedicated logic step
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let frame_dt = self.last_update.elapsed().as_secs_f32();
        self.last_update = Instant::now();

        // If the simulation isn't running or the device is fried, halt physics execution
        if !self.sim_running || self.is_destroyed {
            return;
        }

        // Initialize start timer if it hasn't caught a timestamp yet
        if self.start_time.is_none() {
            self.start_time = Some(Instant::now());
        }
        // Cap frame_dt to prevent "spiral of death" during severe lag spikes
        let frame_dt = frame_dt.min(0.25);
        self.accumulator += frame_dt;

        let dt = 0.001; // Rigid 1ms physics step

        while self.accumulator >= dt {
            self.accumulator -= dt;

            if !self.is_destroyed {
                let bjt = if self.is_custom_mode {
                    &self.custom_bjt
                } else {
                    &self.selected_bjt
                };

                // 1. CALCULATE CORE EBERS-MOLL CURRENT
                let t_j_k = (self.node_temperatures[0] as f64) + crate::models::CELSIUS_TO_KELVIN;
                let v_t = crate::models::K_BOLTZMANN * t_j_k;
                let dynamic_is = bjt.is0
                    * (t_j_k / bjt.t0_k).powi(3)
                    * (-(crate::models::EG_SILICON / crate::models::K_BOLTZMANN)
                        * ((1.0 / t_j_k) - (1.0 / bjt.t0_k)))
                        .exp();

                let exponent = (self.v_be as f64) / v_t;
                let mut i_c = if exponent < 700.0 {
                    (dynamic_is * (exponent.exp() - 1.0)) as f32
                } else {
                    f32::MAX
                };

                // 2. APPLY CIRCUIT TOPOLOGY FEEDBACK (Stability Adjustments)
                let active_voltage_drop = match self.circuit_topology {
                    CircuitTopology::RawVoltageSource => {
                        // No ballast. Transistor takes full rail voltage. Extremely unstable.
                        self.v_ce
                    }
                    CircuitTopology::CollectorLoad { r_load } => {
                        // Load resistor absorbs part of the voltage drop: V_CE = V_CC - (I_C * R_Load)
                        // Load resistor reduces V_CE: V_CE = V_CC - (I_C * R_Load)
                        let calculated_v_ce = self.v_ce - (i_c * r_load);

                        if calculated_v_ce <= crate::models::VCE_SAT {
                            // Hard saturation limit reached
                            i_c = (self.v_ce - crate::models::VCE_SAT).max(0.0) / r_load;
                            crate::models::VCE_SAT
                        } else {
                            calculated_v_ce
                        }
                    }
                    CircuitTopology::EmitterBallast { r_emitter } => {
                        // True negative feedback. As I_C rises, voltage across R_emitter rises,
                        // which actively lowers effective V_BE, putting a massive brake on runaway!
                        let effective_v_be = self.v_be - (i_c * r_emitter);
                        let new_exponent = (effective_v_be.max(0.0) as f64) / v_t;

                        i_c = if new_exponent < 700.0 {
                            (dynamic_is * (new_exponent.exp() - 1.0)) as f32
                        } else {
                            f32::MAX
                        };

                        self.v_ce - (i_c * r_emitter)
                    }
                };

                self.current_dynamic = i_c;
                let power_in = active_voltage_drop * self.current_dynamic;
                let n = self.thermal_profile.nodes.len();

                // Allocate space to store the heat flow differentials for this step
                let mut net_heat_flow = vec![0.0f32; n];

                // Node 0 receives direct electrical power input
                net_heat_flow[0] += power_in;

                // 3. Compute continuous heat flows between adjacent nodes
                for i in 0..n {
                    let t_current = self.node_temperatures[i];

                    let (t_next, r_actual) = if i == n - 1 {
                        // Last internal node (case) dumps into the physical heatsink via the grease interface
                        let r_interface_grease = 0.2;
                        (self.sink_temp, r_interface_grease)
                    } else {
                        (
                            self.node_temperatures[i + 1],
                            self.thermal_profile.nodes[i].r_th,
                        )
                    };

                    let heat_flow = (t_current - t_next) / r_actual;

                    net_heat_flow[i] -= heat_flow;
                    if i < n - 1 {
                        net_heat_flow[i + 1] += heat_flow;
                    } else {
                        // The heat escaping the last node directly feeds into the external heatsink mass!
                        let heat_flow_to_ambient =
                            (self.sink_temp - self.ambient_temp) / self.heat_sink.r_th_sa;
                        let c_th_sink =
                            self.heat_sink.mass_grams * self.heat_sink.material.specific_heat();

                        // Update the discrete heatsink state using fixed 1ms step (dt)
                        self.sink_temp += ((heat_flow - heat_flow_to_ambient) / c_th_sink) * dt;
                    }
                }

                // 4. Integrate temperature shifts using the calculated node capacities
                for j in 0..n {
                    let c_th = self.thermal_profile.nodes[j].c_th;
                    self.node_temperatures[j] += (net_heat_flow[j] / c_th) * dt;
                }
                self.junction_temp = self.node_temperatures[0];
                // 5. Check structural destruction limit using Node 0 (Silicon Core)
                if self.node_temperatures[0] >= bjt.max_temp_c || self.current_dynamic.is_infinite()
                {
                    self.is_destroyed = true;
                    self.sim_running = false;
                    break;
                }
            }
        }

        // Capture graphical points outside the while loop or sample periodically to avoid bloat
        if !self.is_destroyed {
            let time_elapsed = self.start_time.map_or(0.0, |t| t.elapsed().as_secs_f64());
            // Limit history data growth
            if self.history_temp.len() < 10000 {
                self.history_temp
                    .push([time_elapsed, self.junction_temp as f64]);
                self.history_current
                    .push([self.v_be as f64, self.current_dynamic as f64]);
                // For the second graph to plot current vs time uncomment the below code.
                // self.history_current
                //     .push([time_elapsed, self.current_dynamic as f64]);
            }
        }

        // Keep animating smoothly by requesting updates context-wide
        ctx.request_repaint();
    }

    // This handles strictly drawing into the provided UI zone
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        ui.heading("Transistor Heat-Sink & Thermal Runaway Simulator");
        ui.separator();

        // SIMULATION SWITCH CONTROL PANEL
        ui.horizontal(|ui| {
            if self.sim_running {
                if ui.button("⏸ Pause Sim").clicked() {
                    self.sim_running = false;
                }
            } else {
                let btn_text = if self.is_destroyed {
                    "🔄 Reset & Restart"
                } else {
                    "▶ Start Sim"
                };
                if ui.button(btn_text).clicked() {
                    if self.is_destroyed {
                        self.reset_simulation();
                    }
                    self.sim_running = true;
                    self.last_update = Instant::now();
                }
            }

            if ui.button("⏹ Reset").clicked() {
                self.reset_simulation();
            }

            ui.separator();
            ui.label(format!("Junction Temp: {:.2}°C", self.junction_temp));
            ui.label(format!("Collector Current: {:.3} A", self.current_dynamic));

            if self.is_destroyed {
                ui.colored_label(egui::Color32::RED, "💥 TRANSISTOR DESTROYED");
            } else if self.sim_running {
                ui.colored_label(egui::Color32::GREEN, "⚡ RUNNING");
            } else {
                ui.colored_label(egui::Color32::YELLOW, "⏸ IDLE");
            }
        });

        ui.separator();

        // Two-Column Layout (Config on Left, Plots on Right)
        egui::ScrollArea::vertical()
            .auto_shrink([false; 2]) // Keeps it filling the window space comfortably
            .show(ui, |ui| {
                ui.columns(2, |columns| {
                    let left = &mut columns[0];

                    left.heading("Device Configuration Parameters");
                    left.checkbox(
                        &mut self.is_custom_mode,
                        "Enable Custom Transistor Override",
                    );

                    if !self.is_custom_mode {
                        left.label("Active Profile: Standard Silicon 2N3055 Power BJT");
                        left.label(format!(
                            "• Fixed Rth_jc: {} °C/W",
                            self.selected_bjt.r_th_jc
                        ));
                        left.label(format!(
                            "• Max Junction Temp: {} °C",
                            self.selected_bjt.max_temp_c
                        ));
                    } else {
                        left.group(|ui| {
                            ui.label("🔧 Custom Transistor Settings:");
                            ui.horizontal(|ui| {
                                ui.label("Rth Junction-Case (°C/W):");
                                ui.add(egui::Slider::new(&mut self.custom_bjt.r_th_jc, 0.1..=5.0));
                            });
                            ui.horizontal(|ui| {
                                ui.label("Max Safe Temp Limit (°C):");
                                ui.add(egui::Slider::new(
                                    &mut self.custom_bjt.max_temp_c,
                                    75.0..=300.0,
                                ));
                            });
                            ui.horizontal(|ui| {
                                ui.label("Nominal Saturation Current Is0 (A):");
                                let mut val_exp = self.custom_bjt.is0.log10();
                                if ui
                                    .add(egui::Slider::new(&mut val_exp, -15.0..=-9.0).text("10^x"))
                                    .changed()
                                {
                                    self.custom_bjt.is0 = 10.0f64.powf(val_exp);
                                }
                            });
                        });
                    }

                    left.group(|ui| {
                        ui.label("🔌 Input Electrical Stimulus Drives:");
                        ui.horizontal(|ui| {
                            ui.label("V_CE Rail (Volts):");
                            ui.add(egui::Slider::new(&mut self.v_ce, 1.0..=50.0));
                        });
                        ui.horizontal(|ui| {
                            ui.label("Base Drive V_BE (Volts):");
                            ui.add(egui::Slider::new(&mut self.v_be, 0.4..=0.9));
                        });
                        ui.horizontal(|ui| {
                            ui.label("Ambient Temperature (°C):");
                            if ui
                                .add(egui::Slider::new(&mut self.ambient_temp, 0.0..=100.0))
                                .changed()
                                && !self.sim_running
                                && self.history_temp.is_empty()
                            {
                                self.junction_temp = self.ambient_temp;
                                self.sink_temp = self.ambient_temp;
                                self.node_temperatures = vec![self.ambient_temp; 4];
                            }
                        });
                    });

                    left.group(|ui| {
                        ui.label("Circuit Topology Architecture Feedback:");
                        ui.radio_value(
                            &mut self.circuit_topology,
                            CircuitTopology::RawVoltageSource,
                            "Direct Driven (Unregulated)",
                        );

                        let rl = match self.circuit_topology {
                            CircuitTopology::CollectorLoad { r_load } => r_load,
                            _ => 10.0,
                        };
                        if ui
                            .radio_value(
                                &mut self.circuit_topology,
                                CircuitTopology::CollectorLoad { r_load: rl },
                                "Collector Resistive Load",
                            )
                            .clicked()
                        {
                            self.circuit_topology = CircuitTopology::CollectorLoad { r_load: rl };
                        }
                        if let CircuitTopology::CollectorLoad { r_load } =
                            &mut self.circuit_topology
                        {
                            ui.add(egui::Slider::new(r_load, 0.5..=100.0).text("R_Load (Ω)"));
                        }

                        let re = match self.circuit_topology {
                            CircuitTopology::EmitterBallast { r_emitter } => r_emitter,
                            _ => 1.0,
                        };
                        if ui
                            .radio_value(
                                &mut self.circuit_topology,
                                CircuitTopology::EmitterBallast { r_emitter: re },
                                "Emitter Degradation Ballast",
                            )
                            .clicked()
                        {
                            self.circuit_topology =
                                CircuitTopology::EmitterBallast { r_emitter: re };
                        }
                        if let CircuitTopology::EmitterBallast { r_emitter } =
                            &mut self.circuit_topology
                        {
                            ui.add(egui::Slider::new(r_emitter, 0.1..=10.0).text("R_Emitter (Ω)"));
                        }
                    });

                    // DATASHEET GRAPHS (Right Column)
                    let right = &mut columns[1];
                    right.heading("Datasheet Engineering Graphs");

                    let max_temp = if self.is_custom_mode {
                        self.custom_bjt.max_temp_c
                    } else {
                        self.selected_bjt.max_temp_c
                    };

                    right.label("Junction Temperature Transient Curve vs. Time");
                    let temp_points: PlotPoints =
                        self.history_temp.iter().map(|&p| [p[0], p[1]]).collect();
                    let temp_line = Line::new("T_Junction", temp_points)
                        .color(egui::Color32::LIGHT_RED)
                        .name("T_Junction");

                    Plot::new("temp_plot")
                        .view_aspect(1.5)
                        .include_x(0.0) // Start time
                        .include_x(self.history_temp.last().map(|p| p[0]).unwrap_or(10.0)) // End time
                        .include_y(self.ambient_temp as f64)
                        .include_y((max_temp + 40.0) as f64)
                        .x_axis_label("Time elapsed (Seconds)")
                        .y_axis_label("Junction Temperature (°C)")
                        .show(right, |plot_ui| {
                            plot_ui.line(temp_line);
                        });

                    right.separator();

                    right.label("Datasheet Transfer Characteristic: IC vs. VBE");
                    let current_points: PlotPoints =
                        self.history_current.iter().map(|&p| [p[0], p[1]]).collect();
                    let current_line = Line::new("I_C (Dynamic)", current_points)
                        .color(egui::Color32::from_rgb(0, 255, 200)) // Sharp datasheet cyan/teal color
                        .width(2.5)
                        .name("I_C (Dynamic)");

                    Plot::new("datasheet_current_plot")
                        .view_aspect(1.5)
                        .include_x(0.4) // Silicon turn-on lower floor
                        .include_x(0.9) // Silicon max normal VBE drive
                        .include_y(0.0)
                        .include_y(10.0) // Scale to a realistic power BJT current deck
                        .x_axis_label("Base-Emitter Voltage V_BE (Volts)")
                        .y_axis_label("Collector Current I_C (Amperes)")
                        .show(right, |plot_ui| {
                            plot_ui.line(current_line);
                        });
                    // Below code is for displaying the current vs time plot from the commented out code in the logic function.
                    // right.label("Dynamic Collector Current Output Profile");
                    // let current_points: PlotPoints =
                    //     self.history_current.iter().map(|&p| [p[0], p[1]]).collect();
                    // let current_line = Line::new("I_Collector", current_points)
                    //     .color(egui::Color32::LIGHT_BLUE)
                    //     .name("I_Collector");

                    // Plot::new("current_plot")
                    //     .view_aspect(1.5)
                    //     .include_y(0.0)
                    //     .include_y(5.0)
                    //     .x_axis_label("Time elapsed (Seconds)")
                    //     .y_axis_label("Collector Current I_C (Amperes)")
                    //     .show(right, |plot_ui| {
                    //         plot_ui.line(current_line);
                    //     });
                });
            });
        // Display ASCII schematic architecture configuration block to show the circuit layout
        ui.collapsing("View Circuit Schematic", |ui| {
                ui.monospace(match self.circuit_topology {
                    CircuitTopology::RawVoltageSource => {
                        "   [V_CC Supply]\n         │\n         ▼ (Collector)\n     ┌───┴───┐\n───► │  BJT  │\n     └───┬───┘\n         ▼ (Emitter)\n         │\n       [GND]"
                    },
                    CircuitTopology::CollectorLoad { .. } => {
                        "   [V_CC Supply]\n         │\n        [R_Load]\n         │\n         ▼ (Collector)\n     ┌───┴───┐\n───► │  BJT  │\n     └───┬───┘\n         ▼ (Emitter)\n         │\n       [GND]"
                    },
                    CircuitTopology::EmitterBallast { .. } => {
                        "   [V_CC Supply]\n         │\n         ▼ (Collector)\n     ┌───┴───┐\n───► │  BJT  │\n     └───┬───┘\n         ▼ (Emitter)\n         │\n     [R_Emitter]  ◄── Negative Thermal Feedback!\n         │\n       [GND]"
                    }
                });
            });
    }
}

fn main() -> Result<(), eframe::Error> {
    let options = eframe::NativeOptions::default();
    eframe::run_native(
        "Thermal Runaway Simulator",
        options,
        Box::new(|_cc| Ok(Box::new(ThermalApp::default()))),
    )
}
