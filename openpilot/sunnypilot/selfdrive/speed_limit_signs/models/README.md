# Speed limit sign models

Both models read US speed limit signs in mph. They are unmodified copies from
[StarPilot](https://github.com/StarPilotHQ/StarPilot) commit `0b2061d`, folder `starpilot/assets/vision_models`.

| File here | StarPilot file | Job |
|---|---|---|
| `detector.onnx` | `speed_limit_us_detector.onnx` | finds speed limit signs in a 256x256 image |
| `classifier.onnx` | `speed_limit_us_value_classifier.onnx` | reads the number from a 128x128 crop, or rejects it |

**License:** the model files are marked AGPL-3.0 by the Ultralytics tool that trained them, unlike the MIT code around
them. StarPilot publishes its training steps in `docs/how-to/train-speed-limit-vision.md`.

The reading rules in `sign_reader.py` and `sign_tracker.py` are adapted from StarPilot's `speed_limit_vision.py`:
Copyright (c) 2026, firestar5683 and StarPilot contributors, MIT License.
