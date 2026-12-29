# Ball vision

`Camera` owns the Limelight 3A connection. `limelight/ball_pipeline.py` is a Python SnapScript that detects red/blue nectar and yellow pollen using HSV and contour shape. The Control Hub receives results through the FTC SDK; it does not process camera images.

## Setup

1. Configure the Limelight as `limelight` in Robot Controller. In the Limelight web UI, select a free Python pipeline slot (default `CameraConfig.BALL_PIPELINE = 1`), set 320×240 or 640×480, and paste `ball_pipeline.py` into SnapScript.
2. Start **Ball Vision Diagnostics**, press INIT and view the Limelight preview and telemetry. B selects red alliance, X selects blue. Tune HSV and shape thresholds in the SnapScript using real field lighting.
3. Enable `ModuleConfig.ENABLE_CAMERA` for competition TeleOp only after validation.

## API and constraints

- `Actions.ballFrame()` returns a fresh snapshot or `null`. The eight-value SnapScript packet contains a version, actual frame size and up to six largest balls (type, center and radius in pixels). A fresh empty frame contains no balls.
- `BallFrame.collectible(alliance)` filters own nectar and pollen (G408). Intake/storage must independently enforce G407. Apparent radius is not calibrated distance or a storage count.
- The Limelight runs one pipeline at a time. Coordinate the ball and AprilTag slots; switch explicitly with `Actions.selectVisionPipeline(index)` and use `Actions.visionResult()` for matching SDK results. Ball detections are unavailable in tag mode.

[Limelight FTC API](https://docs.limelightvision.io/docs/docs-limelight/apis/ftc-programming) · [SnapScript](https://docs.limelightvision.io/docs/docs-limelight/pipeline-python/snapscript-pipelines)
