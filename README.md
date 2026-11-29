# Robot Arm Choreography Studio

A small, offline Python application for loading URDF robot descriptions,
publishing forward kinematics, and choreographing joint movements through a
browser-based 3D viewer.

The runtime is dependency-free; it uses only the Python standard library and a
current browser. There is no ROS installation, package registry dependency, or
external kinematics library.

## Features

- Loads URDF robot descriptions and publishes forward kinematics
- Moves bounded, continuous, and prismatic joints
- Runs a publish/subscribe and service-oriented TCP/JSON gateway
- Provides a finite-state-machine engine for saved choreography
- Includes an offline WebGL-free Canvas 2D 3D viewer
- Exposes a command-line controller for robots and choreography
- Includes integration tests for gateway, FK, servo, FSM, and viewer behavior

## Quick start

```sh
make demo
```

In another terminal:

```sh
make viewer
```

Open `http://127.0.0.1:8080`, choose `examples/demo_arm.urdf`, and load
`examples/wave.json`. See [QUICKSTART.md](QUICKSTART.md) for the complete
browser and command-line workflow.

## Make targets

| Command | Purpose |
| --- | --- |
| `make build` | Compile all Python source files |
| `make run` | Start the runtime without demo motion nodes |
| `make demo` | Start the runtime with servo and choreography nodes |
| `make viewer` | Start the HTTP viewer on port 8080 |
| `make test` | Run the test suite |
| `make clean` | Remove Python bytecode caches |

## Project layout

- `src/` - runtime, gateway, node, FK, control, and viewer bridge code
- `examples/` - URDF and choreography example files
- `viewer/` - browser interface
- `tests/` - unit and integration tests
- `CHOREOGRAPHY.md` - choreography JSON format and CLI examples

## Runtime ports

The runtime gateway listens on `127.0.0.1:9095` and the browser viewer listens
on `127.0.0.1:8080`.
