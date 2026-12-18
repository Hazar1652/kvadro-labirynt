# kvadro-labirynt

Курсовий проєкт з дисципліни «Програмно-апаратне забезпечення систем рухомих об'єктів».
Квадрокоптер Iris у Gazebo сам злітає, будує карту за 2D LiDAR, шукає шлях A* і проходить
п'ять контрольних точок, обходить перешкоди, а потім сідає. Автопілот - ArduPilot SITL, зв'язок з ним через MAVLink.

Варіант 3: маршрут R03, алгоритм A (A*, манхеттенська евристика, 4 сусіди, вага 1),
безпечний відступ 0,5 м, гранична швидкість 0,8 м/с, допуск точки 0,2 м.
Досліджується згладжування маршруту: вимкнене / одна ітерація / до припинення змін.

## Що потрібно

* Ubuntu 22.04 (перевірено у WSL2), ROS 2 Humble, Gazebo Harmonic;
* зібраний робочий простір з `ardupilot_gz`, `ardupilot_gazebo`, `ardupilot_sitl`.
  За замовчуванням шукається `/opt/ardu_ws`, `~/ardu_ws` або `~/ros2_ws`, інший шлях можна задати через `ARDU_WS`;
* `pymavlink`, `numpy`, `matplotlib`, `coverage`, `ffmpeg` (останнє лише для відео):

```bash
sudo apt install ffmpeg python3-matplotlib
pip3 install pymavlink coverage
```

## Запуск

Усі команди з кореня репозиторію:

```bash
./run.py build                         # пакет складається в ~/kvadro_ws (змінна KVADRO_WS)
./run.py fly base                      # Т1 + Т2: маршрут без перешкод
./run.py fly obstacles scene:=obstacles            # Т3 + Т4
./run.py fly obstacles scene:=obstacles dynamic_at:=-6.0,0.5  # перешкода в заданій точці
./run.py study                         # Т5: smooth_off і smooth_once; режим full дає політ base
./run.py test                          # модульні тести + покриття
./run.py report                        # docs/results.csv і рисунки в docs/figures
```

`fly` приймає будь-які аргументи launch-файла: `smoothing:=once`, `clearance:=0.6`,
`max_speed:=0.6`, `algorithm:=B`, `video:=true` (запис верхньої камери), `gui:=true`.

Політ завершується сам після посадки або аварійної посадки. Зупинити раніше можна через `Ctrl+C`.
Після польоту `tools/bag_export.py` розбирає rosbag у `results/<run>/`:
`track.csv`, `events.jsonl`, `plans.jsonl`, `paths.json`, `map.npz`, `summary.json`.
Сам rosbag (`results/*/bag`) у репозиторій не потрапляє.

Відео: `python3 tools/video.py results/base base.mp4 "Політ без перешкод"`.

## Будова

```
kvadro/            алгоритми без ROS (їх перевіряють тести)
  gridmap.py       сітка, укрупнення, розширення перешкод
  occupancy.py     карта log-odds з LiDAR
  search.py        A* / Dijkstra, параметри алгоритмів A-D
  smoothing.py     градієнтне згладжування, спрощення ламаної, повороти
  planning.py      повний цикл планування, перевірка перекриття шляху
  tracking.py      рух уздовж шляху, профіль швидкості, сектор LiDAR
  mission_fsm.py   стани місії і точки маршруту
  route.py         маршрут з CSV, перерахунок у світові координати
  metrics.py       показники польоту
kvadro/nodes/      вузли ROS 2
launch/            kvadro.launch.py
config/            params.yaml, routes/R03.csv, scenes/*.yaml, sitl.parm
models/            модель дрона з 2D LiDAR і верхня камера
tools/             розбір rosbag, графіки, відео
test/              unittest
docs/diagrams/     схеми Graphviz
```

| Вузол | Що робить |
| --- | --- |
| `mav_link` | MAVLink: режим, arm, зліт, посадка, команди швидкості; видає `/clock`, `/kv/odom`, TF |
| `mapper` | карта зайнятості `/kv/map` з `/scan` і TF |
| `planner` | шлях до `/kv/goal`, перевірка, чи шлях не перекрито, перебудова |
| `follower` | `/kv/cmd_vel` уздовж `/kv/path`, зупинка перед перешкодою |
| `guard` | тайм-аути даних і критична відстань, `/kv/alarm` |
| `mission` | стани місії, точки маршруту, посадка, аварійне завершення |
| `scene` | статичні й динамічна перешкоди (сервіс Gazebo `create`) |
| `camcorder` | запис верхньої камери (лише з `video:=true`) |

## Кілька пояснень

* Цілі маршруту рахуються за формулами методички: `x = x0 - dx`, `y = y0 - dy`, де (x0; y0) - позиція в момент arm.
  Старт у (0; 0), тож цілі лежать у ліву частину світу, x від -4,6 до -8,2.
  Точка 2 за методичкою, (-7,0; -0,5), лежить у тілі стіни x = -7. Її замінено до польоту на (-6,4; -0,5),
  найближче місце з відступом 0,5 м (стовпці fix_dx, fix_dy у R03.csv). Решта точок без змін.
* Gazebo у WSL іде повільніше за реальний час, тому вузли працюють з `use_sim_time`.
  Годинник `/clock` видає `mav_link` за часом ArduPilot (`time_boot_ms`), а в SITL це час симуляції.
* Пошук іде на клітині 0,1 м (карта - 0,05 м). Невідомі клітини дозволені з доплатою 2.
  Біля старту і цілі відступ зменшується до 0,3 м, щоб ціль біля стіни лишалась досяжною.

## Джерела запозичень

Формат команд MAVLink - з документації ArduPilot (Copter, GUIDED, `SET_POSITION_TARGET_LOCAL_NED`).
Модель `models/kvadro_iris` - копія `iris_with_lidar` з `ardupilot_gz_description`, де 3D LiDAR
замінено на 2D. Сторонній код не використовувався.
