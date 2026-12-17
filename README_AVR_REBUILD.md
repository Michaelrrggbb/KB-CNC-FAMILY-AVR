# KB CNC AVR - Mega2560 clean rebuild

This branch is a deliberately isolated AVR firmware baseline.

## Confirmed VM18L signal mapping
- STEP X/Y/Z: D4 / D6 / D12
- DIR X/Y/Z: D2 / D7 / D10
- ENABLE: D8, configured active HIGH (LOW at boot = disabled)

## Motion parameters
- 200 full steps/revolution
- 1/32 microstep
- 1.75 mm screw lead
- 3657.142857 steps/mm
- Feed limit: 100 mm/min

## Serial
115200 baud. Supported commands:
- G0 / G1 with X/Y/Z/F
- G90 / G91
- M17 enable drivers
- M18 / M84 disable drivers
- M112 emergency stop
- M114 report position

## Safety limitations
This is a minimal bring-up firmware, not a finished production CNC controller.
It has no homing, limit-switch handling, probing, arc interpolation, look-ahead,
planner queue, acceleration profile, or verified machine coordinate recovery.
Position is assumed to be zero at power-up. Do not run a cutting program.
Verify STEP/DIR electrically with motor power disabled before connecting motion.
