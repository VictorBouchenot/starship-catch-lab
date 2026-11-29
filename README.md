# starship-catch-lab

A physics simulation of a Starship catch: belly-first fall, powered flip, landing burn and the final approach to the tower arms. The ship is integrated as a 6-degree-of-freedom rigid body and rendered in 3D, with live gauges driven by the same calculation.

<p align="center"><video src="examples/starship-catch-3d.mp4" width="360" controls></video></p>

[Watch the video](examples/starship-catch-3d.mp4) (42 s, portrait).

| Belly-first fall | Flip and burn |
| --- | --- |
| ![Fall](examples/fall.png) | ![Flip and burn](examples/flip-and-burn.png) |
| **Approach to the arms** | **Contact** |
| ![Approach](examples/approach.png) | ![Contact](examples/catch.png) |

## What it computes

- Full rigid-body dynamics: position, velocity, quaternion attitude and angular rates, integrated with RK4. No keyframed motion.
- Variable mass from propellant use, gravity, altitude-dependent drag, gimballed Raptor thrust with engine response limits, and aerodynamic flap torque.
- A feedback controller that flies the flip and the approach to the tower.
- Unilateral spring and damper contact with friction on two moving arms, with engine shutdown on contact.
- Entry-flux reference cards (stagnation-point heating relation over a US-1976 atmosphere).
- Nine live gauges: altitude, vertical speed, tilt, thrust, engines running, propellant used, propellant flow, proper acceleration, dynamic pressure.
- Scale views: ship (52 m) against tower (146 m), a 20 m local scale bar, a rear engine view and a top-down contact view.

## Run

```sh
python -m pip install -r requirements.txt
PYTHONPATH=src python -m unittest discover -s tests -v
```

51 tests cover rotation, contact, actuator limits, the atmosphere layers and unit scaling.

The 3D scene is in `render3d/` (three.js, driven by `data.json`). `node render.mjs START END` writes frames with headless Chrome, then ffmpeg assembles them at 24 fps.

## Model and assumptions

Mass, thrust, drag coefficients, controller gains, wind and the arm geometry are modelling choices, not published flight values. The vehicle size is the public Ship specification (52 m by 9 m). Colours on the hull are illustrative. Results are simulation output, not telemetry.
