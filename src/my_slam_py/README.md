# my_slam_py

ROS 2 Python package for starting SLAM on CyberDog and streaming the live map to a browser.

## Nodes

### `slam_client`

Starts SLAM/mapping on the robot via an action call.

- **Interface**: Action client for `protocol/action/Navigation`
- **Goal**:
  - `nav_type = NAVIGATION_TYPE_START_MAPPING`
  - `outdoor` and `map_name` are populated from parameters

**Algorithm**

1. Read parameters for the map name, outdoor flag, namespace, and action server name.
2. Create an action client targeting `${server_name}`.
3. Wait for the action server to be available.
4. Send a goal to start mapping and log feedback/results.

**Parameters**

- `map_name` (string, default: `laser_map`)
- `outdoor` (bool, default: `false`)
- `server_name` (string, default: `start_algo_task`)


### `map_web_server`

Subscribes to `nav_msgs/OccupancyGrid` and serves a live map view over HTTP.

- **Interface**: Topic subscription to `nav_msgs/msg/OccupancyGrid`
- **HTTP**:
  - `GET /` serves a single-page HTML viewer
  - `GET /map.json` serves the latest map as JSON

**Algorithm**

1. Subscribe to the map topic (default `/map`).
2. On each map update:
   - Validate `width * height == len(data)`.
   - Convert occupancy values to grayscale:
     - `-1` (unknown) becomes mid-gray (205)
     - `0..100` scales to `255..0` (free to occupied)
   - Base64 encode the grayscale image.
   - Store width, height, resolution, timestamp, and image in shared state.
3. Serve the latest map on `/map.json` for polling by the browser.
4. The browser polls every 500 ms and renders the image to a canvas.

**Parameters**

- `map_topic` (string, default: `/map`)
- `host` (string, default: `0.0.0.0`)
- `port` (int, default: `8080`)

## Usage

Build and source:

```bash
colcon build --packages-select my_slam_py
source install/setup.bash
```

Start SLAM:

```bash
ros2 run my_slam_py slam_client
```

Start map web server:

```bash
ros2 run my_slam_py map_web_server
```

Open the viewer:

```
http://<robot-or-host-ip>:8080
```

Launch file:

```bash
ros2 launch my_slam_py map_web_server.launch.py
```
