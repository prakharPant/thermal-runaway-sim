#[derive(Debug, Clone, PartialEq)]
pub enum Material {
    Aluminum,
    Copper,
    Custom(f32), // Custom thermal conductivity/resistance coefficient
}

pub const K_BOLTZMANN: f64 = 8.617333262e-5; // eV/K
pub const EG_SILICON: f64 = 1.11; // Bandgap energy of Silicon in eV
pub const VCE_SAT: f32 = 0.2; // Saturation voltage in Collector-Emitter region
pub const CELSIUS_TO_KELVIN: f64 = 273.15;

#[derive(Debug, Clone)]
pub struct BjtProfile {
    pub name: String,
    pub r_th_jc: f32,    // Junction-to-Case Thermal Resistance (°C/W)
    pub max_temp_c: f32, // Max Operational Junction Temperature (°C)
    pub is0: f64,        // Saturation current at T0 (25°C) in Amperes
    pub t0_k: f64,       // Reference temperature in Kelvin (298.15 K)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CircuitTopology {
    RawVoltageSource,                  // Unregulated direct drive
    CollectorLoad { r_load: f32 },     // Load resistor at Collector
    EmitterBallast { r_emitter: f32 }, // Emitter degradation ballast (High Stability)
}

impl BjtProfile {
    pub fn classic_2n3055() -> Self {
        Self {
            name: "2N3055 (Power BJT)".to_string(),
            r_th_jc: 1.52,
            max_temp_c: 200.0,
            is0: 1e-11, // Typical nominal transport saturation current
            t0_k: 25.0 + CELSIUS_TO_KELVIN,
        }
    }

    pub fn custom() -> Self {
        Self {
            name: "Custom BJT Spec".to_string(),
            r_th_jc: 1.0,
            max_temp_c: 150.0,
            is0: 1e-12,
            t0_k: 25.0 + CELSIUS_TO_KELVIN,
        }
    }
}

impl Material {
    /// Returns the specific heat capacity in J/(g·K)
    pub fn specific_heat(&self) -> f32 {
        match self {
            Material::Aluminum => 0.897,
            Material::Copper => 0.385,
            Material::Custom(c) => *c,
        }
    }
}

#[derive(Debug, Clone)]
pub struct ThermalNode {
    pub name: String,
    pub r_th: f32, // Thermal resistance to the next node (°C/W)
    pub c_th: f32, // Thermal capacitance of this layer (J/°C)
}

#[derive(Debug, Clone)]
pub struct MultiStageCauerModel {
    pub nodes: Vec<ThermalNode>,
}

impl MultiStageCauerModel {
    /// A realistic 4-stage internal profile for a high-power package (e.g., TO-3 or TO-247)
    pub fn typical_power_bjt() -> Self {
        Self {
            nodes: vec![
                ThermalNode {
                    name: "Silicon Junction".to_string(),
                    r_th: 0.15,
                    c_th: 0.05,
                },
                ThermalNode {
                    name: "Die Attach Solder".to_string(),
                    r_th: 0.20,
                    c_th: 0.12,
                },
                ThermalNode {
                    name: "Copper Lead Frame".to_string(),
                    r_th: 0.40,
                    c_th: 0.85,
                },
                ThermalNode {
                    name: "Device Metal Case".to_string(),
                    r_th: 0.55,
                    c_th: 2.50,
                },
            ],
        }
    }
}

#[derive(Debug, Clone)]
pub struct HeatSinkProfile {
    pub material: Material,
    pub mass_grams: f32,
    pub surface_area_cm2: f32,
    pub r_th_sa: f32, // Sink-to-Ambient Thermal Resistance (°C/W)
}
