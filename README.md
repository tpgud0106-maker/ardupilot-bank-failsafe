# ArduPilot Bank-Angle Failsafe

Lua failsafe for a 6-motor tilt-rotor VTOL, written as electrical systems and flight control lead of team Epirus (KRONE UAM club, Kookmin University).

- Watches bank angle at 20 Hz. Past 40 degrees it cuts PWM to the two nacelle motors and forces QSTABILIZE, so the four lift motors recover attitude. It latches until disarm.
- The 40 degree threshold came from MATLAB/Simulink fault-injection simulation, between 35 degrees (false-trigger bound) and 45 degrees (four-motor recovery limit).
- In a real flight, a nacelle damaged by fatigue load triggered this logic and the aircraft landed safely, confirmed from flight logs.

The original file was lost, so `bank_failsafe.lua` is a reimplementation of the flown design. This copy has since been flight-tested successfully. Check the servo channel assignments before use.
