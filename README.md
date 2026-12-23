# GrabABot
Support for household robotics assistants
armedforcesbot.com, brianssecurityguardsystem.com, cropsbot.com, firefighterbot.com, groundskeeperbot.com, housecleanerbot.com, livestockbot.com, policemanbot.com, privatechefbot.com,

## Build

`make` builds the demo and runs the tests (C++17).

## Aircraft cabin crew

`aircrew/` has a safety supervisor for robots that serve passengers on a private jet. See [docs/AIRCREW.md](docs/AIRCREW.md). A [simulated 44-hour shift](docs/SHIFT_SIM.md) tests it in a virtual cabin.

## Real robot

`stretch/` connects the safety layer to a Hello Robot Stretch 3 through ROS 2: [docs/STRETCH.md](docs/STRETCH.md). `mockup/` has drawings for a full-size plywood cabin to test it in: [docs/MOCKUP.md](docs/MOCKUP.md).
