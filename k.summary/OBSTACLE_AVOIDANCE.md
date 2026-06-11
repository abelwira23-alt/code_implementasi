# Obstacle Avoidance Integration

## Cara Kerja

1. **Vision Node** (`vision.py`):
   - Mendeteksi obstacle (buoy) menggunakan YOLO
   - Menghitung `raw_yaw` (PWM 1000-2000) untuk menghindari
   - Publish ke topic:
     - `/detect/object/bool` - True jika obstacle berbahaya
     - `/robot/vision/raw_yaw` - Nilai PWM untuk steering

2. **Obstacle Avoidance Node** (`obstacle_avoidance.py`):
   - Subscribe data dari vision
   - Convert PWM ke radian
   - Publish command ke `/autonomy/pathfollowing`
   - Motor dan rudder akan bergerak otomatis

3. **Differential Control** (`differential_control.py`):
   - Menerima command dari `/autonomy/pathfollowing`
   - Mengirim PWM ke hardware via serial

## Cara Menjalankan

```bash
# Build workspace
cd ~/Desktop/ssh/Testing/lss_afif
catkin_make

# Source environment
source devel/setup.bash

# Jalankan sistem lengkap
roslaunch lss_autonomy lss_system.launch

# Di terminal terpisah, jalankan vision
rosrun lss_vision vision.py
```

## Testing

Untuk test manual tanpa vision:
```bash
# Publish obstacle detected
rostopic pub /detect/object/bool std_msgs/Bool "data: true"

# Publish yaw command (1000-2000)
rostopic pub /robot/vision/raw_yaw std_msgs/Int32 "data: 1300"
```

## Parameter Tuning

Edit di `obstacle_avoidance.py`:
- `base_speed`: Kecepatan saat menghindari (default 0.4)
