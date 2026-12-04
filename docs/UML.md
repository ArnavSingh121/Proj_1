# UML diagrams

The design of the UAV mapping and localization system, drawn from the code as it is. The diagrams are
[Mermaid](https://mermaid.js.org): GitHub draws them in place, and so does VS Code with a Mermaid extension.
Edit the text to change a diagram.

| Diagram | What it shows |
|---|---|
| [Use cases](#use-cases) | Who uses the system and for what (two diagrams) |
| [Components (simulation)](#components-simulation) | The processes of a simulated flight and the ROS 2 topics between them (two diagrams) |
| [Deployment](#deployment) | The three setups (sim laptop, drone, laptop with a ZED) and what runs on each |
| [Classes](#classes) | Our Python nodes and the ROS-free modules they use (three diagrams) |
| [Sequence: one recorded flight](#sequence-one-recorded-flight) | Arm, fly, disarm: how a flight and its map are saved with nobody at the controls |
| [Sequence: one camera frame in the sim](#sequence-one-camera-frame-in-the-sim) | From Gazebo's sensors to RTAB-Map's map and pose |
| [Sequence: sending the 3D map to another group](#sequence-sending-the-3d-map-to-another-group) | `make save-octomap` and what the other group does with the `.bt` |
| [State: flight recorder](#state-flight-recorder) | PX4's armed state turned into flights, and the status in `flight.json` |
| [State: ZED USB publisher](#state-zed-usb-publisher) | How camera, calibration and USB failures are waited out |
| [State: odometry relay](#state-odometry-relay) | Which simulated odometry samples reach RTAB-Map, and the missing-data warnings |
| [State: PX4 vision bridge (work in progress)](#state-px4-vision-bridge-work-in-progress) | When RTAB-Map's pose is sent to PX4, and when it is held back |

## Use cases

Mermaid has no use-case diagram, so these are flowcharts in that style: actors outside the system
boundary, use cases (rounded) inside it. They are split in two to stay readable.

Flying and mapping:

```mermaid
flowchart LR
    operator["«actor»<br/>Operator / pilot"]
    boot["«actor»<br/>Jetson at power-on<br/>(systemd)"]

    subgraph system["UAV Mapping and Localization System"]
        uc_sim(["Run the simulation<br/>make sim, bridge"])
        uc_fly(["Fly the drone<br/>QGroundControl, gamepad, RC radio"])
        uc_camera(["Move the view camera<br/>make camera"])
        uc_reset(["Reset a crashed drone<br/>make reset-drone"])
        uc_map(["Map the surroundings<br/>make rtabmap / jetson / zed-usb"])
        uc_cover(["Watch coverage and map growth<br/>make coverage / map-monitor"])
        uc_pose(["Estimate the drone's pose"])
        uc_record(["Record the flight and its map"])
        uc_vision(["Send the pose to PX4<br/>(work in progress)"])
    end

    px4["«actor»<br/>PX4 flight controller"]

    operator --- uc_sim
    operator --- uc_fly
    operator --- uc_camera
    operator --- uc_reset
    operator --- uc_map
    operator --- uc_cover
    boot --- uc_map

    uc_map ~~~ uc_record
    uc_pose ~~~ uc_vision
    uc_map -.->|"«include»"| uc_pose
    uc_record -.->|"«extend» on arm"| uc_map
    uc_vision -.->|"«extend»"| uc_pose

    uc_fly --- px4
    uc_record --- px4
    uc_vision --- px4
```

Maps and maintenance:

```mermaid
flowchart LR
    operator["«actor»<br/>Operator / pilot"]
    dev["«actor»<br/>Developer"]

    subgraph system["UAV Mapping and Localization System"]
        uc_save(["Save the 2D map<br/>make save-map"])
        uc_octo(["Export the 3D OctoMap<br/>make save-octomap"])
        uc_view(["View an OctoMap<br/>make view-octomap"])
        uc_load(["Serve a saved map on /map<br/>make load-map"])
        uc_replay(["Replay a recorded flight<br/>make replay-flight"])
        uc_map(["Map the surroundings"])
        uc_install(["Install dependencies<br/>make deps / jetson-deps"])
        uc_verify(["Verify the Jetson setup<br/>make jetson-verify"])
        uc_test(["Run the tests<br/>make test"])
    end

    team["«actor»<br/>Other group<br/>(planning, navigation)"]

    operator --- uc_save
    operator --- uc_octo
    dev --- uc_view
    dev --- uc_load
    dev --- uc_replay
    dev --- uc_install
    dev --- uc_verify
    dev --- uc_test

    uc_replay -.->|"«include»"| uc_map

    uc_octo --- team
    uc_load --- team
```

- **Map the surroundings** runs in all three setups; only the camera differs (simulated OakD-Lite, ZED with
  its SDK on the Jetson, ZED over plain USB on a laptop). Replaying a flight runs the same mapping on the
  recorded camera data.
- **Record the flight** extends mapping: it is on by default (`flight_recorder:=true`) and starts when PX4 arms.
- PX4 is a secondary actor: it is flown, its armed state starts and ends recordings, and (work in progress)
  it receives RTAB-Map's pose as vision.

## Components (simulation)

The processes of `make sim`, `make bridge`, `make rtabmap` and `make mavros`, in two diagrams. Solid arrows
are ROS 2 topics, dashed arrows other links (MAVLink, Gazebo transport, service calls, child processes, files).

Sensing and mapping:

```mermaid
flowchart LR
    subgraph gz["PX4 SITL + Gazebo Harmonic (make sim)"]
        drone["x500_depth in default_warehouse<br/>OakD-Lite RGB-D 15 Hz, lidar_3d,<br/>IMU, ground-truth odometry"]
    end

    bridge["ros_gz bridge<br/>(make bridge)"]
    relay["odom_relay.py"]
    tf["static TF<br/>base_link → camera, lidar"]

    subgraph rtab["RTAB-Map (make rtabmap)"]
        vo["rgbd_odometry<br/>(odometry:=visual)"]
        slam["rtabmap"]
        viz["rtabmap_viz"]
    end
    db[("rtabmap.db")]
    out["/rtabmap/map, mapPath, cloud_map,<br/>octomap_full, localization_pose"]

    drone -->|gz transport| bridge
    bridge -->|"/uav/rgb, /uav/depth<br/>+ camera_info"| vo
    bridge -->|"/uav/rgb, /uav/depth<br/>+ camera_info"| slam
    bridge -->|"/uav/lidar/points<br/>(lidar:=true)"| slam
    bridge -->|"/uav/odom"| relay
    relay -->|"/uav/odom_checked<br/>(odometry:=sim)"| slam
    vo -->|"/rtabmap/odom"| slam
    tf -->|"/tf_static"| slam
    slam --> viz
    slam -.->|writes| db
    slam --> out
```

Flight control, recording and tools:

```mermaid
flowchart TB
    pad["Gamepad / RC radio"]
    qgc["QGroundControl"]
    orbit["camera_orbit.py<br/>(make camera)"]
    px4["PX4 SITL + Gazebo"]
    mavros["MAVROS<br/>(make mavros)"]
    rtab["RTAB-Map"]

    subgraph rec["Flight recording"]
        recorder["flight_recorder.py"]
        bag["ros2 bag record"]
        savedb["save_map_db.py"]
    end
    flights[("flight_recordings/")]

    monitors["coverage_monitor.py<br/>map_monitor.py, save_map.py"]
    vision["px4_vision_bridge.py<br/>(work in progress)"]

    pad -.->|joystick| qgc
    pad -.->|"/dev/input/js*"| orbit
    orbit -.->|"gz transport"| px4
    qgc <-.->|MAVLink| px4
    px4 <-.->|MAVLink| mavros

    mavros -->|"/mavros/state"| recorder
    rtab -->|"/rtabmap/map"| recorder
    recorder -.->|reset services| rtab
    recorder -.->|start, SIGINT| bag
    recorder -.->|at landing| savedb
    savedb -.->|backup, get_map| rtab
    bag -.-> flights
    savedb -.-> flights

    rtab -->|"/rtabmap/map, mapPath"| monitors
    rtab -->|"TF odom → base_link"| vision
    vision -->|"/mavros/vision_pose/pose"| mavros
```

On the drone the same picture holds with the ZED ROS 2 wrapper in place of Gazebo and the bridge (topics
under `/zed/zed_node/`), the ZED's own visual-inertial odometry in place of `rgbd_odometry`, and MAVROS on
the Jetson's UART. With `make zed-usb`, `zed_usb_publisher.py` stands in for the wrapper.

## Deployment

The three setups and what runs on each. The drone and the ZED laptop run the same RTAB-Map setup; only the
source of depth differs (ZED SDK on the Jetson's GPU, OpenCV stereo matching on the laptop's CPU).

```mermaid
flowchart LR
    subgraph sim["«device» Laptop: simulation"]
        s_px4["«execution env»<br/>PX4 SITL + Gazebo Harmonic<br/>sim/models, sim/worlds"]
        s_qgc["QGroundControl 5.0.8"]
        s_ros["«execution env» ROS 2 Humble<br/>bridge, odom_relay, RTAB-Map,<br/>MAVROS, flight_recorder, tools/"]
        s_qgc <-->|MAVLink UDP| s_px4
        s_px4 -->|"gz transport,<br/>MAVLink UDP"| s_ros
    end

    subgraph drone["«device» Drone"]
        cam["«device»<br/>Stereolabs ZED"]
        jet["«device» Jetson, JetPack 6<br/>ZED SDK + ROS 2 wrapper,<br/>RTAB-Map, MAVROS, flight_recorder<br/>proj1-mapping.service at boot"]
        fcu["«device»<br/>PX4 flight controller"]
        cam -->|"USB 3 / GMSL"| jet
        jet <-->|"MAVLink, UART TELEM2"| fcu
    end

    subgraph zl["«device» Laptop + ZED"]
        zcam["«device»<br/>Stereolabs ZED"]
        zros["zed_usb_publisher.py<br/>(CPU stereo depth),<br/>RTAB-Map, laptop/*.sh"]
        zcam -->|"USB (UVC), VGA"| zros
    end

    jet -.->|"flight recording, copied<br/>(make replay-flight)"| s_ros
    jet -.->|"same ROS_DOMAIN_ID<br/>(rtabmap_viz)"| s_ros
```

## Classes

Our Python code: ROS 2 nodes (subclasses of rclpy's `Node`) and the plain modules they use, which hold the
logic the tests check without ROS. Launch files and shell scripts are left out, and only the main attributes
are shown. The `<<module>>` classes have no ROS in them, which is what lets `make test` run without a
simulator or camera.

Flight recording and maps (`tools/`):

```mermaid
classDiagram

    class Node {
        <<rclpy>>
        +declare_parameter()
        +create_subscription()
        +create_publisher()
        +create_client()
        +create_timer()
        +get_logger()
    }

    class FlightRecorder {
        -root: str
        -db: str
        -topics: list
        -autosave_every: float
        -min_free_gb: float
        -events: Queue
        -grid: OccupancyGrid
        -folder: str
        -bag: Popen
        -reset_map: Client
        -reset_odom: Client
        +on_state(msg: State)
        +on_map(msg: OccupancyGrid)
        +work()
        +start(reset: bool)
        +start_bag()
        +check_bag()
        +check_disk()
        +stop_bag(timeout)
        +write_grid()
        +finish()
        +interrupted()
    }

    class ArmWatcher {
        -armed: bool or None
        +update(connected, armed) str
    }

    class flight_tools {
        <<module>>
        +MIN_POSES
        +ODOM_RESET
        +disk_low(path, min_free_gb)
        +new_flight_folder(root, now)
        +set_latest(root, folder)
        +write_manifest(folder, fields)
        +count_poses(path)
        +bag_files(bag_dir)
        +bag_summary(bag_dir)
        +timestamp(now)
    }

    class map_tools {
        <<module>>
        +grid_stats(data)
        +to_pgm(width, height, data)
        +from_pgm(raw)
        +save(path_base, width, height, data, resolution, origin)
        +load(yaml_path)
        +yaw_from_quaternion(x, y, z, w)
        +block_coverage(data, width, resolution, origin)
        +draw_coverage(blocks, drone)
    }

    class save_map_db {
        <<script>>
        +main(db, out)
    }

    class CoverageMonitor {
        -drone: tuple
        -best: float
        -restarts: list
        +on_map(msg)
        +on_path(msg)
    }

    class MapMonitor {
        -writer: csv.writer
        -poses: int
        -last_known: int
        +on_map(msg)
        +on_path(msg)
    }

    class SaveMap {
        -grid: OccupancyGrid
        +on_map(msg)
    }

    class LoadMap {
        -pub: Publisher
    }

    Node <|-- FlightRecorder
    Node <|-- CoverageMonitor
    Node <|-- MapMonitor
    Node <|-- SaveMap
    Node <|-- LoadMap
    FlightRecorder *-- "1" ArmWatcher : watcher
    FlightRecorder ..> flight_tools : uses
    FlightRecorder ..> map_tools : uses
    FlightRecorder ..> save_map_db : runs at landing
    CoverageMonitor ..> map_tools : uses
    MapMonitor ..> map_tools : uses
    SaveMap ..> map_tools : uses
    LoadMap ..> map_tools : uses
```

`FlightRecorder` runs `save_map_db.py` as a child process at landing rather than importing it, so a crash in
the export never takes the recorder down.

Sensors and localization (`sim/`, `zed_usb/`, `tools/px4_vision_bridge.py`, `jetson/verify.py`):

```mermaid
classDiagram

    class Node {
        <<rclpy>>
        +declare_parameter()
        +create_subscription()
        +create_publisher()
        +create_client()
        +create_timer()
        +get_logger()
    }

    class OdomRelay {
        -last: tuple
        -dropped: int
        -max_speed: float
        -staleness: Staleness
        -pub: Publisher
        -tf: TransformBroadcaster
        +on_odom(msg: Odometry)
        +relay(msg: Odometry)
        +check_stale()
    }

    class Staleness {
        -timeout: float
        -last: float
        -silent: bool
        +seen(now) str
        +report(now) str
    }

    class sensor_checks {
        <<module>>
        +odometry_problem(position, orientation, stamp, last, max_speed) str
        +with_covariance(covariance) list
    }

    class ZedUsb {
        -cap: VideoCapture
        -w: int
        -h: int
        -map_l
        -map_r
        -P
        -fx_baseline: float
        -sgbm: StereoSGBM
        -failures: int
        +wait_for_camera() tuple
        +wait_for_calibration(calib, serial, res) tuple
        +reopen() bool
        +split(frame) tuple
        +depth(left, right)
        +step() bool
        +spin()
    }

    class zed_usb_publisher {
        <<module functions>>
        +find_zed(sys_root) tuple
        +download_calibration(serial, path)
        +load_calibration(path, res, w, h) tuple
        +flip_calibration(Kl, Dl, Kr, Dr, R, T, w, h) tuple
        +disparity_to_depth(disp, fx_baseline, min_depth, max_depth)
        +other_depth_sources(node) list
    }

    class VisionBridge {
        -parent: str
        -child: str
        -max_gap: float
        -max_age: float
        -tf: Buffer
        -last_stamp: Time
        -sending: bool or None
        +tick()
        +state(sending, why)
        +report()
    }

    class Verify {
        <<jetson/verify.py>>
        -msgs: dict
        -count: dict
        -tf: Buffer
        +store(name, msg)
        +rate(name) float
    }

    Node <|-- OdomRelay
    Node <|-- ZedUsb
    Node <|-- VisionBridge
    Node <|-- Verify
    OdomRelay *-- "1" Staleness : staleness
    OdomRelay ..> sensor_checks : uses
    ZedUsb ..> zed_usb_publisher : uses
```

Sim camera (`sim/camera_orbit.py`):

```mermaid
classDiagram

    class Orbit {
        -azimuth: float
        -distance: float
        -height: float
        +reset()
        +step(hat_x, hat_y, zoom_in, zoom_out, dt)
        +offset() tuple
    }

    class Pad {
        -hat_x: int
        -hat_y: int
        -zoom_in: float
        -zoom_out: float
        -buttons: set
        +apply(data)
        +moving() bool
    }

    class FirstPerson {
        -node: gz.transport.Node
        -topic: str
        -frame: tuple
        -on: bool
        +toggle()
        +show()
    }

```

`Pad` decodes the gamepad, `Orbit` turns it into a camera offset for Gazebo's follow camera, and
`FirstPerson` shows the drone's RGB camera in a window. All three talk to Gazebo through its own transport
(`gz.transport`), not through ROS 2.

## Sequence: one recorded flight

`tools/flight_recorder.py` from arm to disarm. The node receives messages on rclpy's thread and does all
the slow work (service calls, the bag, file writes) on its own `work` thread, fed by a queue.

```mermaid
sequenceDiagram
    autonumber
    actor Op as Operator
    participant PX4
    participant MAV as MAVROS
    participant FR as FlightRecorder<br/>(rclpy thread)
    participant AW as ArmWatcher
    participant W as FlightRecorder<br/>(work thread)
    participant RM as RTAB-Map
    participant Bag as ros2 bag record
    participant SDB as save_map_db.py
    participant FS as flight folder

    Op->>PX4: arm (QGroundControl or commander takeoff)
    PX4-->>MAV: HEARTBEAT, armed
    MAV->>FR: /mavros/state (connected, armed=true)
    FR->>AW: update(connected, armed)
    AW-->>FR: "takeoff"
    FR->>W: events.put("takeoff")
    activate W
    W->>FS: new_flight_folder(root, now)
    W->>RM: rgbd_odometry/reset_odom
    W->>RM: rtabmap/reset
    Note over W,RM: The map now starts at the takeoff point
    W->>Bag: Popen(ros2 bag record -o bag/ topics)
    activate Bag
    W->>FS: write_manifest(status=flying)
    deactivate W

    loop every autosave seconds (30) while flying
        RM-->>FR: /rtabmap/map (latched)
        W->>FS: write_grid() writes map.pgm + map.yaml atomically
        W->>Bag: check_bag() (once), check_disk()
        opt less than min_free_gb (3 GB) free
            W->>Bag: SIGINT
            Bag-->>W: closed
            Note over W,Bag: The map is still saved at landing
        end
    end

    Op->>PX4: land, disarm
    MAV->>FR: /mavros/state (armed=false)
    FR->>AW: update(connected, armed)
    AW-->>FR: "landed"
    FR->>W: events.put("landed")
    activate W
    W->>FS: write_grid() first, in case the battery is pulled
    W->>Bag: SIGINT, wait up to 60 s
    Bag-->>W: bag closed
    deactivate Bag
    W->>SDB: run --db rtabmap.db --out folder
    activate SDB
    SDB->>RM: rtabmap/backup (flush the database)
    SDB->>RM: rtabmap/get_map
    RM-->>SDB: OccupancyGrid
    SDB->>FS: map.pgm, map.yaml, rtabmap.db
    SDB->>SDB: rtabmap-export --cloud --poses
    SDB->>FS: cloud.ply, poses.txt
    SDB-->>W: exit code
    deactivate SDB
    W->>FS: write_manifest(status=saved or grid only, sizes)
    alt at least MIN_POSES (3) poses
        W->>FS: set_latest(root, folder)
    else armed on the bench without moving
        Note over W,FS: latest is left unchanged
    end
    deactivate W
```

A lost MAVLink link (`connected=false`) produces no event, so it is never mistaken for a landing. If the
recorder starts while PX4 is already armed, `ArmWatcher` returns `"joined"` and recording starts without
resetting the map.

## Sequence: one camera frame in the sim

```mermaid
sequenceDiagram
    autonumber
    participant GZ as Gazebo<br/>(x500_depth)
    participant BR as ros_gz bridge
    participant OR as odom_relay.py
    participant VO as rgbd_odometry
    participant SL as rtabmap
    participant TF as /tf
    participant MON as coverage_monitor

    GZ->>BR: RGB + depth image, camera info (15 Hz)
    GZ->>BR: ground-truth odometry
    BR->>OR: /uav/odom
    OR->>OR: odometry_problem() and with_covariance()
    alt odometry:=visual (default)
        BR->>VO: /uav/rgb/image, /uav/depth/image, camera_info
        VO->>VO: match features with the last keyframe
        alt tracking lost
            VO->>VO: reset (Odom/ResetCountdown 1)
            Note over VO,SL: RTAB-Map starts a new map in the same database
        end
        VO->>TF: odom → base_link
        VO->>SL: /rtabmap/odom
    else odometry:=sim
        OR->>TF: odom → base_link
        OR->>SL: /uav/odom_checked
    end
    BR->>SL: rgb, depth, camera_info (approx. sync, 20 ms)
    opt every 1 / detection_rate seconds (default 0.5 s)
        SL->>SL: add a node, look for loop closures, update the grid
        SL->>TF: map → odom
        SL-->>MON: /rtabmap/map, /rtabmap/mapPath
        SL-->>SL: /rtabmap/cloud_map, /rtabmap/octomap_full
    end
```

## Sequence: sending the 3D map to another group

```mermaid
sequenceDiagram
    autonumber
    actor Op as Operator
    participant RM as make rtabmap
    participant MK as make save-octomap
    participant EX as rtabmap-export
    participant FS as ~/maps
    actor Team as Other group
    participant OS as octomap_server or octovis

    Op->>RM: Ctrl+C
    RM->>RM: write the rest of the map to rtabmap.db
    Op->>MK: make save-octomap OUT=~/maps/warehouse
    alt RTAB-Map still running
        MK-->>Op: "Stop RTAB-Map first"
    else OUT_octomap.bt already exists
        MK-->>Op: "pick another OUT"
    else
        MK->>EX: --octomap --Grid/RayTracing true rtabmap.db
        EX->>FS: warehouse_octomap.bt (5 cm cells, map frame)
        EX->>FS: warehouse_octomap.ply
    end
    Op->>Team: send the .bt
    Team->>OS: load it as an OcTree
```

## State: flight recorder

`ArmWatcher` turns PX4's armed state into events, and `FlightRecorder` acts on them.

```mermaid
stateDiagram-v2
    [*] --> Unknown : node starts
    Unknown --> Idle : disarmed
    Unknown --> Recording : armed / "joined", map kept
    Idle --> Recording : armed / "takeoff", reset odometry and map
    Recording --> Saving : disarmed / "landed"
    Saving --> Idle : flight.json written
    Recording --> [*] : node stopped / interrupted()

    state Recording {
        [*] --> BagRunning : topics given and enough disk
        [*] --> MapOnly : no topics, or disk low
        BagRunning --> MapOnly : less than min_free_gb free / stop_bag()
        BagRunning --> BagRunning : every autosave s / write_grid()
        MapOnly --> MapOnly : every autosave s / write_grid()
    }

    note right of Unknown
        connected = false is ignored in every state:
        a lost link is neither a landing nor a takeoff
    end note
```

The `status` field of each flight's `flight.json`:

```mermaid
stateDiagram-v2
    [*] --> flying : start()
    flying --> saved : finish(), save_map_db.py succeeded
    flying --> grid_only : finish(), save_map_db.py failed
    flying --> interrupted : node stopped mid-flight
    saved --> [*]
    grid_only --> [*]
    interrupted --> [*]
    note right of grid_only
        written as "grid only"
    end note
```

## State: ZED USB publisher

`zed_usb/zed_usb_publisher.py` never exits because of the camera; the launch file restarts it if it ever
does. It refuses to start only when another node (the ZED SDK wrapper) already publishes depth, so CPU and
SDK depth never mix. A corrupt calibration download is renamed `.bad` and fetched again.

```mermaid
stateDiagram-v2
    [*] --> WaitingForCamera
    WaitingForCamera --> WaitingForCamera : no camera or bad frame / retry 1 s
    WaitingForCamera --> WaitingForCalibration : first frame of a known resolution
    WaitingForCalibration --> WaitingForCalibration : offline or corrupt / retry 5 s
    WaitingForCalibration --> CheckingDepthSources : calibration loaded, rectification and SGBM set up
    CheckingDepthSources --> Refused : another node publishes depth
    Refused --> [*]
    CheckingDepthSources --> Streaming : none

    state Streaming {
        [*] --> Reading
        Reading --> Publishing : good frame
        Reading --> Reading : unexpected size or OpenCV error / skip frame
        Publishing --> Reading : rgb, depth, camera_info published
    }

    Streaming --> Reconnecting : read failed (USB disconnect)
    Reconnecting --> Reconnecting : not back yet / retry 1 s
    Reconnecting --> Streaming : camera back at the same resolution
    Streaming --> [*] : Ctrl+C
```

## State: odometry relay

`sim/odom_relay.py`: each sample is checked on its own (`sensor_checks.odometry_problem`), and `Staleness`
warns once when the stream goes silent and once when it resumes.

```mermaid
stateDiagram-v2
    [*] --> NeverReceived
    NeverReceived --> Receiving : first sample
    NeverReceived --> Silent : nothing for timeout (1 s) / warn
    Receiving --> Silent : nothing for timeout / warn "Odometry missing"
    Silent --> Receiving : sample / log "Odometry resumed"

    state Receiving {
        [*] --> Check
        Check --> Valid : finite, unit quaternion, time forward, speed at most max_speed
        Check --> Dropped : otherwise / warn, count it
        Valid --> [*] : publish /uav/odom_checked with covariance (and TF in sim odometry mode)
        Dropped --> [*]
    }
```

## State: PX4 vision bridge (work in progress)

`tools/px4_vision_bridge.py` polls TF at 30 Hz and logs only when it changes between sending and not
sending. When it stops sending, PX4's EKF2 drops vision after 0.4 s and its own failsafe takes over.

```mermaid
stateDiagram-v2
    [*] --> Unreported
    Unreported --> Sending : new, recent pose
    Unreported --> NotSending : no transform, stale or old pose
    Sending --> NotSending : no transform
    Sending --> NotSending : no new pose for max_gap (0.3 s)
    Sending --> NotSending : pose older than max_age (1 s)
    NotSending --> Sending : new, recent pose / log "Sending vision pose to PX4"
    Sending --> Sending : new pose / publish /mavros/vision_pose/pose
```
