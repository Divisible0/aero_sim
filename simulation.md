# Simulation files

An `.aero_sim` file describes one simulation: which model is used, how the air moves and how many particles show it. It is a plain text file, so any text editor works.

## Example

An F-16 that slowly turns in the wind:

```
aero_sim 1

model {
    file     = "../assets/obj/f16/f16.obj"
    position = (0, 6, 0)
    turning  = (0, 20, 0)        # one turn in 18 seconds
}

air {
    velocity = (0, 0, -30)
    pull     = 12
}

particles {
    spacing      = 0.25
    layerSpacing = 2
    margin       = 1
}
```

Save it in `simulations/`, for example as `f16_turning.aero_sim`, and start it with the path of the file:

```bash
./build/aero_sim simulations/f16_turning.aero_sim
```

Without a path, the program starts the file set in `src/main.cpp`.

## Format

- The first line is always `aero_sim 1`. The number is the version of the format.
- Settings are written as `name = value` inside of a block: `block { }`.
- Everything after a `#` is a comment.

| Value | Written as |
|---|---|
| Number | `0.5` |
| Vector (x, y, z) | `(0, -20, 0)` |
| Text | `"path/to/model.obj"` |

All values are in **meters, seconds and degrees**. The y axis points up and the ground is at y = 0.

## Settings

### `model`

| Setting | Meaning | Default |
|---|---|---|
| `file` | Path of the `.obj` file, starting at the folder of the simulation file. Full paths work too. | required |
| `position` | Where the model is, in meters | `(0, 0, 0)` |
| `rotation` | Rotation around the x, y and z axis at the start, in degrees | `(0, 0, 0)` |
| `turning` | How fast the rotation changes, in degrees per second | `(0, 0, 0)` |
| `scale` | Meters per unit of the model file, `0.001` for a model in millimeters | `1` |

The surface of the model has to be closed. Its colors come from the `.mtl` file.

### `air`

| Setting | Meaning | Default |
|---|---|---|
| `velocity` | Speed and direction of the undisturbed air, in m/s | required |
| `acceleration` | Additional acceleration of the particles, in m/s² | `(0, 0, 0)` |
| `pull` | How quickly particles follow the air, per second | `1` |

How the air flows around the model is calculated from `velocity`. This takes more time than a computer has for a live picture, so the simulation runs in slow motion. Fast air and small models take the longest. A model that turns takes much longer too, because the cells of the air are made again in every step.

After a collision, a particle takes about `speed / pull` meters to follow the air again. One sixth of the model length works well: for the 15 m long F-16 at 30 m/s, that is `30 / 2.5 = 12`. With a much smaller value, particles bounce off and fly away in straight lines.

With an `acceleration`, the undisturbed air settles at `velocity + acceleration / pull`.

### `particles`

The particles start in layers that face the wind and cross a box around the model. The size of the box is calculated from the model.

| Setting | Meaning | Default |
|---|---|---|
| `spacing` | Distance between the particles in a layer, in meters | required |
| `layerSpacing` | Distance between two layers, in meters | required |
| `margin` | Space between the model and the edge of the box, in meters | required |

Smaller distances show more detail but need more computing power. Half the `spacing` means about four times as many particles, half the `layerSpacing` about twice as many.
