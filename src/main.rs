mod models;

use crate::models::{BjtProfile, CircuitTopology, HeatSinkProfile, Material, VCE_SAT};
use eframe::egui;
use std::time::Instant;

pub struct ThermalApp {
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
    pub history: Vec<[f64; 2]>,
    pub node_temperatures: Vec<f32>, // Parallel to thermal_profile.nodes
    pub start_time: Instant,
    pub last_update: Instant,
    pub is_destroyed: bool,
}

impl Default for ThermalApp {
    fn default() -> Self {
        Self {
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
            history: Vec::new(),
            start_time: Instant::now(),
            last_update: Instant::now(),
            is_destroyed: false,
        }
    }
}

impl eframe::App for ThermalApp {
    // Optional but highly recommended: Put your physics updates in the dedicated logic step
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let frame_dt = self.last_update.elapsed().as_secs_f32();
        self.last_update = Instant::now();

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

                        if calculated_v_ce <= VCE_SAT {
                            // Hard saturation limit reached
                            i_c = (self.v_ce - VCE_SAT).max(0.0) / r_load;
                            VCE_SAT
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

                // 2. Allocate space to store the heat flow differentials for this step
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

                        // Update the discrete heatsink state using your fixed 1ms step (dt)
                        self.sink_temp += ((heat_flow - heat_flow_to_ambient) / c_th_sink) * dt;
                    }
                }

                // 4. Integrate temperature shifts using the calculated node capacities
                for j in 0..n {
                    let c_th = self.thermal_profile.nodes[j].c_th;
                    self.node_temperatures[j] += (net_heat_flow[j] / c_th) * dt;
                }

                // 5. Check structural destruction limit using Node 0 (Silicon Core)
                if self.node_temperatures[0] >= bjt.max_temp_c || self.current_dynamic.is_infinite()
                {
                    self.is_destroyed = true;
                    break;
                }
            }
        }

        // Capture graphical points outside the while loop or sample periodically to avoid bloat
        if !self.is_destroyed {
            let time_elapsed = self.start_time.elapsed().as_secs_f64();
            // Limit history data growth
            if self.history.len() < 5000 {
                self.history.push([time_elapsed, self.junction_temp as f64]);
            }
        }

        // Keep animating smoothly by requesting updates context-wide
        ctx.request_repaint();
    }

    // This handles strictly drawing into the provided UI zone
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        ui.heading("Transistor Heat-Sink & Thermal Runaway Simulator");

        // Example UI components using the modern mutable UI reference
        ui.horizontal(|ui| {
            ui.label(format!("Junction Temp: {:.2}°C", self.junction_temp));
            if self.is_destroyed {
                ui.colored_label(egui::Color32::RED, "💥 DESTROYED!");
            } else {
                ui.colored_label(egui::Color32::GREEN, "NORMAL OPERATIONAL TIER");
            }
        });

        ui.group(|ui| {
            ui.label("Select Circuit Design Profile:");
            ui.radio_value(
                &mut self.circuit_topology,
                CircuitTopology::RawVoltageSource,
                "Direct Unregulated Drive",
            );
            ui.radio_value(
                &mut self.circuit_topology,
                CircuitTopology::CollectorLoad { r_load: 10.0 },
                "Collector Load Resistor (10 Ω)",
            );
            ui.radio_value(
                &mut self.circuit_topology,
                CircuitTopology::EmitterBallast { r_emitter: 1.0 },
                "Emitter Ballast Stabilizer (1 Ω)",
            );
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
