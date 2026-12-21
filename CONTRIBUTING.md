# Contributing to CONCERT navigation

A small change with a reproducible example is easy to review. Good starting points include checking a companion package revision, documenting a simulation failure, or adding a regression test for a mismatched parameter.

## Before opening a pull request

1. Reproduce the issue on an isolated simulation or with a failing configuration test. Identify the launch file and the exact behavior you expect.
2. Keep changes to motion limits, footprint, costmaps or recovery behaviors separate from documentation cleanup. Explain the effect on the command path and what should happen when a scan is stale.
3. From the repository root, install PyYAML if needed and run the offline suite.

```bash
python3 -m unittest discover -s tests -v
git diff --check
```

Launch tests inspect how arguments are passed to lightweight stand-ins. They do not execute Nav2, load plugins or validate a physical robot.

## Testing with ROS 2

Rebuild the package in your workspace, source the overlay and follow the [simulation guide](docs/simulation.md). For navigation changes, record the map, starting pose, goal and observed result. Check the planner and controller lifecycle states, scan alignment, velocity chain and goal cancellation. For changes to collision handling, include observations in simulation with and without an obstacle.

When reporting results, say which steps you ran and which you could not run. Include the ROS distribution, Nav2 version, simulator version, relevant package revisions and launch arguments. Avoid posting private maps, credentials, internal hostnames, raw camera data or unredacted logs.

## Reporting problems

Use [GitHub Issues](https://github.com/ADVRHumanoids/concert_nav2/issues/new/choose) for reproducible problems. For a sensitive issue, contact the maintainer listed in [package.xml](concert_navigation/package.xml) privately before posting details.
