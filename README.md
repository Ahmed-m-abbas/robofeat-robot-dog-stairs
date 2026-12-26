# Robot Dog vs Stairs

The complete code from the RoboFeat video **"Make a Robot Dog Climb Stairs | Webots Python Tutorial"**
A simulated Spot robot dog climbs stairs in the free simulator Webots, with one Python file.

## What you need
- Python 3 (tested with 3.15.3 and 3.13.3). On Windows, tick "Add python.exe to PATH".
- [Webots R2027a](https://cyberbotics.com). Tested on Windows.

## Run it
1. In Webots, make a new project with a new world. No background picture is needed.
2. In the scene tree, set `WorldInfo` > `basicTimeStep` to `10`.
3. Add the robot `Spot` (you need the internet the first time).
4. Set Spot's `supervisor` to `TRUE`.
5. Put `spot_stairs.py` in `controllers/spot_stairs/` inside your project.
6. Set Spot's `controller` to `spot_stairs`.
7. Save the world, press Reset, then Run.

The code adds the light, the floor and the stairs.

## Try this
Change the numbers at the top of the file:
- `STEP_HEIGHT = 0.21` and `LEAN = 0.03`

The same start always gives the same result. To test again, move Spot by 2 or 3 cm first.

## Good to know
This is a physics simulation, not a real robot. The code knows where the stairs are; there is no camera.

## Credits
- Simulator: Webots by Cyberbotics (Apache 2.0)
- Robot model: Spot, original model by Greg McKechnie, from the Webots library, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0). The model is not in this repository.

Not made, sponsored or endorsed by Boston Dynamics or Cyberbotics.
