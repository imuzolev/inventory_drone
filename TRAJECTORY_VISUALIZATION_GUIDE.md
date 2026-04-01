# 🗺️ ТРАЕКТОРИЯ И ОБЛАКО ТОЧЕК - ПОЛНОЕ РУКОВОДСТВО

## 📋 ОБЗОР

Система позволяет записывать и визуализировать:
1. **Траектория дрона** - красная линия движения дрона
2. **Облако точек** - .ply файл с LiDAR данными
3. **2D карта** - вид сверху с путем и статистикой
4. **3D карта** - трехмерная визуализация траектории
5. **Статистика** - детальные метрики полета

---

## 🚀 БЫСТРЫЙ СТАРТ

### Вариант 1: Автоматический запуск (Рекомендуется)

```bash
cd /mnt/c/CORTEXIS/Drone_new_method
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Запустить полный цикл с записью
bash scripts/run_trajectory_recording.sh
```

**Что происходит:**
1. Запускается Gazebo + PX4 симуляция
2. Запускается SLAM (FAST-LIO2)
3. Запускается Trajectory Recorder (записывает позиции)
4. Запускается Point Cloud Exporter (записывает облако)
5. Запускается Control System (Loop2 + Nav2)
6. Вы отправляете миссию навигации
7. После завершения - автоматически создаются карты

---

## 🔧 КОМПОНЕНТЫ СИСТЕМЫ

### 1. Trajectory Recorder Node
**Файл:** `src/telemetry/trajectory_recorder/trajectory_recorder_node.py`

**Что делает:**
- Подписывается на `/drone/slam/pose` (позиция дрона)
- Записывает в CSV файл каждую позицию с метками времени
- Сохраняет облако точек траектории в .ply формат

**Входные топики:**
- `/drone/slam/pose` (PoseWithCovarianceStamped)
- `/odometry` (альтернатива)

**Выходные файлы:**
- `trajectory.csv` - в реальном времени
- `trajectory.ply` - облако траектории (ASCII формат)

**Запуск:**
```bash
# Вручную (если нужно)
python3 src/telemetry/trajectory_recorder/trajectory_recorder_node.py
```

**CSV структура:**
```
timestamp,time_secs,pose_x,pose_y,pose_z,orientation_x,orientation_y,orientation_z,orientation_w,covariance_trace,distance_from_start
2026-03-28T12:34:56.789,-9.500,0.000,0.200,0.000,0.000,1.000,0.000,0.000,0.001,0.000
2026-03-28T12:34:56.890,-9.450,0.020,0.205,0.000,0.000,1.000,0.000,0.000,0.001,0.043
...
```

---

### 2. Point Cloud Exporter
**Файл:** `scripts/export_pointcloud_to_ply.py`

**Что делает:**
- Подписывается на `/drone/perception/lidar/filtered`
- Записывает все LiDAR точки в .ply файл
- Раскрашивает точки по высоте (Z): синий (низко) → красный (высоко)
- Сохраняет в ASCII и бинарном формате

**Входные топики:**
- `/drone/perception/lidar/filtered` (PointCloud2)

**Выходные файлы:**
- `pointcloud_combined.ply` - ASCII формат (полный размер)
- `pointcloud_combined_binary.ply` - Бинарный формат (меньше)

**Запуск:**
```bash
# Вручную
python3 scripts/export_pointcloud_to_ply.py --output-dir /tmp/results
```

---

### 3. Trajectory Map Generator
**Файл:** `scripts/generate_trajectory_map.py`

**Что делает:**
- Читает trajectory.csv
- Генерирует 2D карту (вид сверху)
- Генерирует 3D карту (трехмерная визуализация)
- Рисует красную линию траектории (с градиентом)
- Добавляет статистику и метки полок

**Входной файл:**
- `trajectory.csv`

**Выходные файлы:**
- `trajectory_2d_map.png` - вид сверху
- `trajectory_3d_map.png` - 3D вид
- `trajectory_statistics.txt` - детальные метрики

**Запуск вручную:**
```bash
python3 scripts/generate_trajectory_map.py \
  --csv /tmp/trajectory.csv \
  --output-dir /tmp/results \
  --title "My Mission"
```

---

### 4. RViz Конфигурация
**Файл:** `config/rviz_trajectory_visualization.rviz`

**Визуализирует в реальном времени:**
- 📍 SLAM pose (стрелка)
- ☁️ LiDAR points (облако точек)
- 📍 Planned path (зелёная линия)
- 📍 Trajectory path (красная линия)
- 🗺️ Global costmap (сетка препятствий)

**Запуск RViz:**
```bash
rviz2 -d config/rviz_trajectory_visualization.rviz
```

---

## 📊 ПОЛНЫЙ ЦИКЛ МИССИИ

### Шаг 1: Подготовка
```bash
cd /mnt/c/CORTEXIS/Drone_new_method
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Создать папку для результатов
MISSION_DIR="/tmp/drone_mission_$(date +%s)"
mkdir -p "$MISSION_DIR"
```

### Шаг 2: Запуск всех компонентов в отдельных терминалах

**Терминал 1 - Симуляция:**
```bash
bash scripts/launch_sim.sh
```

**Терминал 2 - SLAM:**
```bash
ros2 launch fast_lio2_wrapper fast_lio2.launch.py use_sim_time:=true
```

**Терминал 3 - Trajectory Recorder:**
```bash
python3 src/telemetry/trajectory_recorder/trajectory_recorder_node.py \
  --ros-args -p output_dir:="$MISSION_DIR"
```

**Терминал 4 - Point Cloud Exporter:**
```bash
python3 scripts/export_pointcloud_to_ply.py --output-dir "$MISSION_DIR"
```

**Терминал 5 - Control System:**
```bash
ros2 launch drone_bringup loop2_barcode.launch.py enable_aisle_entry_controller:=true &
ros2 launch nav2_config nav2.launch.py use_sim_time:=true
```

**Терминал 6 - RViz Визуализация (опционально):**
```bash
rviz2 -d config/rviz_trajectory_visualization.rviz
```

### Шаг 3: Отправить миссию навигации

```bash
# Дрон летит к입口 коридора
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: -5.0, y: 0.0, z: 0.5}}}}"
```

### Шаг 4: Дождаться завершения миссии

- Дрон летит по маршруту Nav2
- Переходит на rack_follower при входе
- Проходит вдоль стены
- Сканирует QR коды
- Возвращается на dock
- Траектория записывается в CSV
- Облако точек записывается в PLY

### Шаг 5: Завершить запись (Ctrl+C в каждом терминале)

```bash
# Закрыть все процессы
pkill -f "ros2 launch"
pkill -f "export_pointcloud"
pkill -f "trajectory_recorder"
```

### Шаг 6: Генерировать карты

```bash
# Автоматическая генерация (если используете run_trajectory_recording.sh)
# ИЛИ вручную:

python3 scripts/generate_trajectory_map.py \
  --csv "$MISSION_DIR/trajectory.csv" \
  --output-dir "$MISSION_DIR" \
  --title "Drone Warehouse Mission"
```

---

## 📸 РЕЗУЛЬТАТЫ

### Файлы сохраняются в `MISSION_DIR`:

```
MISSION_DIR/
├── trajectory.csv                    # Сырые данные позиций
├── trajectory.ply                    # Облако траектории (ASCII)
├── trajectory_2d_map.png             # 📊 2D карта сверху (КРАСНАЯ линия!)
├── trajectory_3d_map.png             # 📊 3D карта траектории
├── trajectory_statistics.txt         # 📋 Детальная статистика
├── pointcloud_combined.ply           # ☁️ Все LiDAR точки (ASCII)
├── pointcloud_combined_binary.ply    # ☁️ Все LiDAR точки (бинарный)
├── mission_analysis_report.txt       # 📄 Анализ результатов
├── sim.log                           # Логи симуляции
├── slam.log                          # Логи SLAM
├── trajectory_recorder.log           # Логи recorder
└── pointcloud_exporter.log           # Логи exporter
```

---

## 🎨 ВИЗУАЛИЗАЦИЯ РЕЗУЛЬТАТОВ

### Просмотр 2D карты

```bash
# Linux/WSL
xdg-open /tmp/drone_mission_*/trajectory_2d_map.png

# macOS
open /tmp/drone_mission_*/trajectory_2d_map.png

# Windows (через WSL)
explorer.exe "$(wslpath -w /tmp/drone_mission_*/trajectory_2d_map.png)"
```

**На этой карте вы увидите:**
- 🟢 Зелёная точка - старт
- 🔴 Красная звёзда - конец
- 🔴 Красная линия - траектория дрона
- 🟦 Голубой прямоугольник - левая полка
- 🟪 Фиолетовый прямоугольник - правая полка
- 🟩 Зелёная пунктирная линия - вход в коридор
- 📊 Статистика в углу (расстояние, время, скорость)

### Просмотр облака точек

```bash
# Установить PCL viewer (если нет)
sudo apt install pcl-tools

# Просмотр облака
pcl_viewer /tmp/drone_mission_*/pointcloud_combined.ply

# ИЛИ использовать MeshLab (GUI)
meshlab /tmp/drone_mission_*/pointcloud_combined.ply
```

**На облаке точек:**
- 🔵 Синие точки - низко (близко к земле)
- 🟢 Зелёные точки - средняя высота
- 🔴 Красные точки - высоко (потолок/стены вверху)

### Просмотр статистики

```bash
cat /tmp/drone_mission_*/trajectory_statistics.txt
```

**Вы увидите:**
```
╔════════════════════════════════════════════════════════╗
║           DRONE TRAJECTORY STATISTICS REPORT            ║
╠════════════════════════════════════════════════════════╣
║ Start Position:    (-9.500, 0.000, 0.200)
║ End Position:      (-9.400, 0.500, 0.200)
║ Total Points:      284
║
║ Distance Metrics:
║   Total Distance:  18.234 m
║   Straight Line:   17.891 m
║   Ratio (Total/Str): 1.019
║   Avg Step:        0.064237 m
║   Max Step:        0.086432 m
║
║ Time Metrics:
║   Duration:        92.34 s
║   Average Speed:   0.1975 m/s
║
║ Altitude Metrics:
║   Average Alt:     0.451 m
║   Max Altitude:    0.654 m
║   Min Altitude:    0.185 m
║   Altitude Range:  0.469 m
╚════════════════════════════════════════════════════════╝
```

---

## 🔍 АНАЛИЗ РЕЗУЛЬТАТОВ

### Автоматический анализ

```bash
python3 scripts/analyze_mission_results.py \
  --output-dir /tmp/drone_mission_12345
```

**Выведет:**
- 📊 Статистику траектории
- ☁️ Информацию о облаке точек
- 📋 KPI данные (если доступны)

### Что смотреть:

1. **Total Distance vs Straight Distance**
   - Должны быть близко (>0.9 ratio)
   - Это показывает, как хорошо дрон придерживался прямого пути

2. **Average Speed**
   - Должна быть стабильной (0.15-0.3 м/с типично)
   - Скачки скорости указывают на рывки управления

3. **Altitude Range**
   - Должна быть минимальной (идеально <0.3 м)
   - Большие скачки = проблемы с управлением высотой

4. **Point Cloud Size**
   - Больше точек = лучше детали
   - Типично 100K-500K точек за миссию

---

## ⚙️ КОНФИГУРАЦИЯ

### Параметры Trajectory Recorder

**Файл:** `src/telemetry/trajectory_recorder/trajectory_recorder_node.py`

```python
# Максимум точек в памяти
max_points: 10000

# Частота обновления CSV
csv_update_rate: 10.0  # Hz
```

### Параметры Point Cloud Exporter

**Файл:** `scripts/export_pointcloud_to_ply.py`

```python
# Максимум точек в облаке
max_points: 1000000
```

### Параметры Map Generator

**Файл:** `scripts/generate_trajectory_map.py`

```python
# Размер фигуры
figsize=(14, 10)

# DPI (качество)
dpi=150
```

---

## 🐛 TROUBLESHOOTING

### Проблема: CSV файл пустой

**Решение:**
1. Проверьте что `/drone/slam/pose` публикуется:
   ```bash
   ros2 topic echo /drone/slam/pose
   ```
2. Убедитесь что SLAM запущена
3. Проверьте права доступа на `/tmp` директорию

### Проблема: PLY файл не создается

**Решение:**
1. Проверьте что LiDAR данные публикуются:
   ```bash
   ros2 topic echo /drone/perception/lidar/filtered
   ```
2. Убедитесь что Point Cloud Exporter запущена
3. Проверьте логи: `pointcloud_exporter.log`

### Проблема: Карта не генерируется

**Решение:**
1. Убедитесь что `trajectory.csv` существует
2. Проверьте права доступа
3. Проверьте зависимости:
   ```bash
   pip3 install matplotlib numpy
   ```

### Проблема: RViz не показывает траекторию

**Решение:**
1. Убедитесь что `/drone_trajectory` топик публикуется
2. Проверьте Fixed Frame в RViz (должен быть `map`)
3. Увеличьте размер точек в RViz

---

## 📚 ПРОДВИНУТОЕ ИСПОЛЬЗОВАНИЕ

### Экспорт в Google Earth

```bash
# Конвертировать CSV в KML
python3 << 'EOF'
import csv
import simplekml

kml = simplekml.Kml()
with open('trajectory.csv') as f:
    reader = csv.DictReader(f)
    for row in reader:
        x = float(row['pose_x'])
        y = float(row['pose_y'])
        kml.newpoint(name="Point", coords=[(y, x)])

kml.save("trajectory.kml")
EOF
```

### Анимация траектории

```bash
# Создать видео из кадров (требует ffmpeg)
ffmpeg -framerate 10 -i trajectory_frame_%04d.png \
  -c:v libx264 -pix_fmt yuv420p trajectory.mp4
```

### Сравнение нескольких миссий

```bash
# Наложить несколько траекторий
python3 scripts/generate_trajectory_map.py \
  --csv mission1/trajectory.csv \
  --overlay mission2/trajectory.csv \
  --overlay mission3/trajectory.csv
```

---

## 🎯 ПРИМЕРЫ ИСПОЛЬЗУЕМЫХ СЛУЧАЕВ

### Отладка: Почему дрон ошибается в стену?

1. Откройте 2D карту
2. Посмотрите красную линию
3. Если линия прерывистая или качается - проблема с контроллером
4. Если линия прямая но смещена от центра - проблема калибровки

### Анализ: Как улучшить read rate штрихкодов?

1. Откройте 3D карту
2. Посмотрите высоту траектории
3. Если Z скачет - камера не видит коды (высота меняется)
4. Если Z стабильна - может быть освещение или скорость

### Оптимизация: Как ускорить полет?

1. Посмотрите Average Speed в статистике
2. Посмотрите Duration
3. Увеличьте базовую скорость в rack_follower_params.yaml
4. Повторите тест и сравните результаты

---

## 🚀 ИНТЕГРАЦИЯ С D.5

При запуске **Фазы D.5 (Full Mission Cycle)**, добавьте:

```bash
# В run_trajectory_recording.sh или вручную

# 1. Запустить все как обычно
# 2. После завершения миссии:

# Автоматический анализ
python3 scripts/analyze_mission_results.py \
  --output-dir "$MISSION_DIR" \
  --kpi-csv "$MISSION_DIR/kpi_record.csv"

# Генерировать отчет
echo "Mission completed at $(date)" >> "$MISSION_DIR/mission_report.txt"
```

---

## 📖 ДОПОЛНИТЕЛЬНЫЕ РЕСУРСЫ

- PLY формат: http://paulbourke.net/dataformats/ply/
- RViz документация: https://github.com/ros2/rviz
- PCL Tutorial: https://pointclouds.org/documentation/tutorials/

---

**Версия:** 1.0
**Последнее обновление:** 28 марта 2026 г.

