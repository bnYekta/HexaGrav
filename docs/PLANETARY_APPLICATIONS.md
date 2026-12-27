# Planetary & Extreme-Terrain Analog Applications

## Why Parameterize Gravity on Legged Microcontrollers?

University rover challenges, aerospace STEM labs, and hobbyist extreme-terrain robotics prototypes typically build and test physical 6-legged platforms on Earth ($1g \approx 9.81\text{ m/s}^2$) while targeting mission concepts for lower-gravity environments (lunar regolith skylights, Martian canyons, icy moon vents, or microgravity asteroid/dwarf-planet hops).

Because joint gravitational holding torque scales **linearly** with $g$:

| Regime | Preset Constant | Surface Gravity ($m/s^2$) | Scale Relative to Earth |
| --- | --- | --- | --- |
| Ceres | `GravityPreset::Ceres` | `0.280` | `0.029x` |
| Europa | `GravityPreset::Europa` | `1.315` | `0.134x` |
| Moon | `GravityPreset::Moon` | `1.625` | `0.166x` |
| Mars | `GravityPreset::Mars` | `3.72076` | `0.379x` |
| Earth | `GravityPreset::Earth` | `9.80665` | `1.000x` |
| Custom | `GravityPreset::Custom` | User supplied | Arbitrary |

## Practical Engineering Workflows Enabled by HexaGrav

1. **Actuator Sizing Without Hardware Burnout**  
   Before ordering 18 servos or running 1:1 hardware under Earth's $9.81\text{ m/s}^2$ gravity, run `hexagrav-sim compare-planets` or compile `examples/04_Planetary_Gravity_Comparison` to verify whether your selected actuator `stallTorqueNm` and battery internal resistance `sourceInternalResistanceOhm` trigger brownout risk under Earth testing while staying nominal under Mars/Lunar load assumptions.
2. **Dynamic Shock Factor Modeling (`verticalAccelLoadFactor`)**  
   Set `cfg.environment.verticalAccelLoadFactor = 1.5f` or `2.0f` during touchdown phases to quantify transient impact torque margins on stiff rocky substrates.
3. **Gravity-Offloaded Sim-to-Real Verification**  
   Using `GravityComp::torqueToFeedforwardRad`, teams running suspended bungee/counterweight rigs or underwater neutral-buoyancy analogs can switch `EnvironmentConfig` directly to `GravityPreset::Moon` or `GravityPreset::Custom` so position feedforward compensation does not over-compensate an offloaded frame.
4. **Slope & Body-Leveling Power Auditing**  
   Pass `bodyPitchRad` / `bodyRollRad` corresponding to $25^\circ$–$45^\circ$ crater slopes into `GravityComp::estimateHexapodTorques` and `hexagrav-sim compare-planets --pitch-deg 30` to measure how hillside body leveling redistributes lateral torque onto coxa joints before attempting real slope climbs.
