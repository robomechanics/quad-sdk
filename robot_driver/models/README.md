# Policy models (ONNX)

Put ONNX policy files for the learned controllers in this folder. Everything
here except this README is gitignored, so model files are never committed.

## Using a model

1. Copy the file here, e.g. `robot_driver/models/my_policy.onnx`.
2. Set its name in `robot_driver/config/robot_driver.yaml`:

   ```yaml
   model_path: my_policy.onnx
   ```

3. Rebuild so both are installed: `colcon build --packages-select robot_driver`.

`model_path` also accepts an absolute path to a file anywhere on disk.
