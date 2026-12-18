# Skydive-RUA integration

This package keeps the [RoboParty Python policy](https://github.com/Roboparty/skydive-RUA/tree/31199fc2e7154d96ed7731cc0c96e826104120c1) and [Go media worker](service) separate from the Solved-Dive simulator. The Python CLI loads its bundled pad example via a relative import. The module path for the worker remains unchanged for compatibility.

From the repository root, run `python -m pip install -e ./packages/rua` to install the policy on its own. Use `rua --help` to list commands. The LIBERO and pad examples additionally need the main project's simulation dependencies. See the [experiment guide](../../docs/development.md#optional-skydive-rua-experiment) and [third-party notices](../../THIRD_PARTY_NOTICES.md).
