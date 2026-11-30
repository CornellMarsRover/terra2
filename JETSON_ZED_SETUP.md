# Jetson ZED astronaut-autonomy setup

Use this guide on the NVIDIA Jetson/Linux computer, from the root of the
`terra2` repository. Do not run the ZED depth node on macOS.

## 1. Install the matching ZED SDK and Python API

Check the Jetson Linux/L4T version:

```bash
cat /etc/nv_tegra_release
```

Install the Stereolabs ZED SDK release that exactly matches that L4T/JetPack
version. The official Jetson instructions are:

<https://docs.stereolabs.com/docs/development/zed-sdk/linux/work-with-nvidia-jetson>

After installing the SDK, install its matching Python API with the same system
Python that ROS 2 uses:

```bash
test -f /usr/local/zed/get_python_api.py
python3 /usr/local/zed/get_python_api.py
python3 -c "import pyzed.sl as sl; print('pyzed import OK')"
```

Do not use a generic `pip install pyzed`. The binding must match the installed
ZED SDK, JetPack/CUDA version, CPU architecture, and Python version.

If `get_python_api.py` is missing, stop and install the matching ZED SDK first.

## 2. Install the repository dependencies

```bash
sudo apt-get update
sudo apt-get install -y alsa-utils libportaudio2 curl unzip
source /opt/ros/humble/setup.bash
./run setup
./run gesture-setup
./run voice-setup
```

On a Jetson, install the NVIDIA-supported PyTorch build before running
`gesture-setup`. Do not replace it with an incompatible desktop PyTorch wheel.

Download the offline voice model if it is not already present:

```bash
mkdir -p models
if [ ! -d models/vosk-model-small-en-us-0.15 ]; then
  curl -fL -o /tmp/vosk-model-small-en-us-0.15.zip \
    https://alphacephei.com/vosk/models/vosk-model-small-en-us-0.15.zip
  unzip /tmp/vosk-model-small-en-us-0.15.zip -d models
fi
```

## 3. Configure the FIFINE K031B USB wireless microphone

Connect the K031B USB receiver to the Jetson before launching the voice node.
Linux should expose it as a standard USB audio input; no FIFINE-specific driver
is required. Turn on the bodypack transmitter and confirm that its frequency
matches the receiver.

List the ALSA and PortAudio inputs:

```bash
lsusb
arecord -l
python3 -m sounddevice
```

In the `sounddevice` output, note the input index or device name associated with
the FIFINE/USB receiver. Test the system-default input with a five-second mono,
16 kHz recording:

```bash
arecord -f S16_LE -r 16000 -c 1 -d 5 /tmp/fifine-test.wav
aplay /tmp/fifine-test.wav
```

If that records the wrong input, select the FIFINE card shown by `arecord -l`,
for example `-D plughw:1,0`.

## 4. Build only the required ROS packages

`--packages-up-to` also builds required dependencies such as `cmr_msgs`:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --packages-up-to cmr_zed astronaut_autonomy
source install/setup.bash
```

Run the startup validator before connecting the autonomy output to any rover
drive path:

```bash
./run jetson-check \
  --voice-model "$(pwd)/models/vosk-model-small-en-us-0.15" \
  --audio-device FIFINE
```

Optional known-good SHA-256 values can be enforced with `--pose-sha256` and
the paired `--voice-checksum-file`/`--voice-sha256` arguments.

## 5. Run the system

Terminal 1 — publish synchronized ZED image and depth data:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run cmr_zed threaded
```

Terminal 2 — run human gesture recognition:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
./run gesture
```

The default `yolo26n-pose.pt` nano model is intentionally retained for Jetson.
Disabling `publish_debug_image` skips annotated-image rendering and publishing,
which reduces CPU, memory-copy, and ROS bandwidth overhead. Enable it only while
diagnosing perception.

The production configuration already disables debug images, runs YOLO at 7.5
FPS, keeps only the newest synchronized frame, and independently watches camera
and depth freshness. A measured lower-resolution test can be started with:

```bash
./run gesture \
  -p inference_rate_hz:=5.0 \
  -p model_input_size:=512 \
  -p enable_performance_logging:=true
```

Revalidate gesture/keypoint behavior before keeping a resolution below 640.

Terminal 3 — run command fusion, mission control, and offline voice fallback:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
./run astronaut-mission \
  enable_voice:=true \
  voice_model_path:="$(pwd)/models/vosk-model-small-en-us-0.15" \
  voice_audio_device:="FIFINE"
```

`voice_audio_device` accepts either a device-name substring or the numeric
PortAudio input index printed by `python3 -m sounddevice`. Because
Linux device indices can change after reboot or when USB devices are moved, the
name is preferable when the printed name is stable. If `"FIFINE"` does not
match the listed name, use the exact receiver name or its numeric index.

The node prefers low-overhead 16 kHz capture and falls back to the receiver's
native rate, using 50 ms mono PCM16 blocks and a 0.5 second maximum audio age.
It automatically retries a disconnected receiver
and publishes audio level/clipping status on
`/autonomy/astronaut/voice_status`. Optional field-safe wake-phrase mode is:

```bash
./run astronaut-mission \
  enable_voice:=true \
  voice_model_path:="$(pwd)/models/vosk-model-small-en-us-0.15" \
  voice_audio_device:="FIFINE" \
  voice_wake_phrase:="rover" \
  voice_require_wake_phrase:=true
```

Record real FIFINE samples under quiet and rover-noise conditions before tuning
confidence or gain:

```bash
./run voice-record --audio-device FIFINE --output voice_samples/quiet
./run voice-record --audio-device FIFINE --output voice_samples/motor_noise \
  --wake-phrase rover
```

Keep the default small Vosk model. The wake phrase is part of its constrained
grammar and does not start an additional neural network.

The mission launch produces drive proposals only. Physical drive output remains
disabled unless the separately reviewed drive adapter is explicitly enabled.

## 6. Verify ROS data

```bash
ros2 topic hz /zed/image
ros2 topic type /camera/points
ros2 topic echo /autonomy/astronaut/perception
ros2 topic echo /autonomy/astronaut/mission_state
ros2 topic echo /autonomy/astronaut/drive_command
ros2 topic echo /autonomy/astronaut/voice_status
```

Expected camera topic types:

- `/zed/image`: `sensor_msgs/msg/Image`
- `/camera/points`: `sensor_msgs/msg/PointCloud2`

Capture a real Jetson performance run after all three terminals are stable:

```bash
./run jetson-benchmark 60 artifacts/jetson_benchmark
```

This records ROS topic rates, process CPU/RSS, and `tegrastats` GPU/thermal
output when supported. It does not generate a pass/fail result or substitute
for reviewing the recorded data.

## 7. Optional TensorRT evaluation

Keep the `.pt` model as the recovery path. Export a TensorRT engine only on the
target JetPack/CUDA/TensorRT installation, then select it without changing the
node:

```bash
python3 - <<'PY'
from ultralytics import YOLO
YOLO("src/astronaut_autonomy/config/yolo26n-pose.pt").export(
    format="engine", imgsz=640, half=True, device=0
)
PY
./run gesture -p model_path:=/absolute/path/to/yolo26n-pose.engine
```

Replay identical images through both models and compare keypoint tensor shape,
ordering, confidence, coordinates, all five gesture outputs, and selected depth
targets before using the engine in a mission. Engines are not portable across
arbitrary JetPack/TensorRT versions.

## `ModuleNotFoundError: No module named 'pyzed'`

First run:

```bash
python3 /usr/local/zed/get_python_api.py
python3 -c "import pyzed.sl as sl; print('pyzed import OK')"
```

If the direct import succeeds but `ros2 run cmr_zed threaded` still fails,
compare the Python interpreters:

```bash
which python3
python3 -m pip show pyzed
head -1 install/cmr_zed/lib/cmr_zed/threaded
```

The ROS executable and the Python installation containing `pyzed` must use the
same interpreter. Rebuild `cmr_zed` and `astronaut_autonomy` from the same
shell after correcting the environment.
