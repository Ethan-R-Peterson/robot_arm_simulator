# Quick start

## Requirements

- Python 3
- A current browser
- macOS, Linux, or Windows with a POSIX-compatible `make` command

No third-party Python packages are required.

## Run the demo

From the project root, open terminal 1:

```sh
make demo
```

Open terminal 2 and start the viewer:

```sh
make viewer
```

Visit `http://127.0.0.1:8080`.

1. Click **Choose URDF** and load `examples/flex_arm.urdf`.
2. Click **Choose JSON** and load `examples/open_jar.json`.
3. Click **Run editor**.
4. Drag to orbit, scroll to zoom, and shift-drag to pan.

Press `Ctrl+C` in both terminals to stop.

## Run without demo motion nodes

```sh
make run
```

This starts the parameter server and FK publishers but not the servo or finite
state machine.

## Test

```sh
make build
make test
make clean
```
