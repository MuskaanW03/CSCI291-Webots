# Webots E-puck Maze Explorer

An e-puck robot explores a maze without a stored map, measures the light at each dead end, then drives back to the brightest one. Written in C for the Webots simulator.

## How it works

1. **Explore:** follow the left wall, taking any opening on the left. At a wall ahead, turn right if possible; otherwise it is a dead end.
2. **Measure:** record the light level at each dead end, along with the route to it.
3. **Prune:** a run back along the previous segment cancels it, so the stored route stays the direct one from the start.
4. **Return to start:** the tour ends when a dead end is found close to the starting point.
5. **Go to the light:** align in the start slot, replay the stored route to the brightest dead end and stop.

## Robot sensors

| Device | Purpose |
|---|---|
| `ds_front`, `ds_left`, `ds_right` | Distance sensors with a 0.30 m range |
| `light` | Light sensor facing upwards |
| Wheel position sensors | Measure distance travelled and turn angles |

## Project structure

```
controllers/week_8_controller/   controller source and Makefile
worlds/my_world.wbt              maze, light and e-puck
```

## Requirements

- Webots R2025a
- Internet access the first time the world is opened, to download the Webots models it references

## Running it

1. Open `worlds/my_world.wbt` in Webots.
2. Open `controllers/week_8_controller/week_8_controller.c` in the Webots editor and click **Build**.
3. Reset and run the simulation. Progress is printed in the Webots console.

## Settings

Constants at the top of the controller set speeds, wall thresholds and turn calibration.

- `TEST_MODE`: `1` drive straight, `2` print sensors, `3` turn test, `4` drive to the next event, `5` full run (default)
- `DEBUG_PRINTS`: set to `1` for alignment details and the move log

## Limitations

The distance thresholds and calibration values are tuned for this robot and maze, so a different layout may need them adjusted.
