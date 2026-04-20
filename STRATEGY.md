# Стратегия публикаций LinkedIn — CORTEXIS Autonomous Drone

---

## 1. Тексты для публикаций

Каждый пост содержит английский текст (для публикации) и русский перевод (для тебя).

### Пост 1 — Видео Goto Mission (3 мин, с субтитрами)

**Английский (публикуем):**

**Заголовок:**
> I gave my drone zero information about the room. 60 seconds later, it built this map.

**Текст:**
> Most robotics demos are scripted. This one isn't.
>
> The drone has no prior map. It takes off, explores the space autonomously using frontier-based exploration, and builds a 2D occupancy grid in real time.
>
> Once the map is ready, I click any point — and the drone flies there on its own. A* path planning, obstacle avoidance, all running on a custom stack.
>
> No waypoints. No pre-programmed routes. Just "go there."
>
> What would you want it to do next?
>
> #ROS2 #Robotics #SLAM #Drones #BuildInPublic

**Русский перевод (для меня):**

> Большинство робототехнических демо — постановочные. Это — нет.
>
> У дрона нет карты. Он взлетает, автономно исследует пространство по фронтирам и строит 2D occupancy grid в реальном времени.
>
> Когда карта готова, я кликаю любую точку — дрон летит туда сам. Планирование A*, обход препятствий — всё на собственном стеке.
>
> Никаких вейпоинтов. Никаких заранее записанных маршрутов. Просто "лети туда."
>
> Что бы вы хотели, чтобы он делал дальше?

#### Субтитры к видео (English)

```
Hey, welcome.
Let me show you what I've been building —
an autonomous drone
that navigates indoor spaces
with zero prior knowledge.

No pre-built maps.
No waypoints.
No remote control.

The idea is simple:
drop a drone into an unknown room —
and it figures out the space on its own.

It uses frontier-based exploration —
a classic algorithm from 1997.
The drone looks for boundaries
between known and unknown space,
picks the most promising one,
and flies there.

As it moves, a LiDAR sensor
scans the surroundings,
and SLAM builds a 2D map in real time.
No GPS. Pure laser geometry.

Once the map exists,
the drone becomes a tool.
Click any point —
it plans a path and flies there.
A-star search, obstacle avoidance,
all running on a custom stack.

The long-term goal
is warehouse inventory.
A drone that flies between shelving aisles,
reads barcodes,
and returns to its dock — fully autonomous.

But before you can scan anything,
you need to solve navigation.
The drone has to fly safely
in tight, cluttered spaces
without hitting walls or losing its position.

That's what this demo is about.
Not the final product —
the foundation.
Exploration, mapping, point-to-point flight.

The stack is ROS 2, PX4 autopilot,
and Gazebo for simulation.
Everything you see here runs in a simulator —
physics, sensors, flight dynamics —
all modeled.

The exploration and planning code
is written from scratch.
No Nav2 framework for this part.
Raw frontier detection, A-star planning,
pure pursuit path following.
I wanted to understand every layer.

This is Phase 0.
The drone can explore, build a map,
navigate to any reachable point,
and return to its dock
using an ArUco marker for precision landing.

Next up — autonomous exploration.
The drone will map an entire unknown space on its own,
then barcode scanning and aisle-by-aisle navigation.
Thanks for watching.
If this kind of thing interests you —
I'll be sharing more as the project grows.
```

#### Субтитры к видео (Русский)

```
Привет.
Покажу, над чем я работаю —
автономный дрон,
который перемещается внутри помещений
без каких-либо предварительных данных.

Никаких готовых карт.
Никаких вейпоинтов.
Никакого дистанционного управления.

Идея простая:
помести дрон в незнакомую комнату —
и он сам разберётся в пространстве.

Он использует frontier-based exploration —
классический алгоритм 1997 года.
Дрон ищет границы
между известным и неизвестным пространством,
выбирает самую перспективную
и летит туда.

По мере движения LiDAR-сенсор
сканирует окружение,
а SLAM строит 2D-карту в реальном времени.
Без GPS. Чистая лазерная геометрия.

Когда карта построена,
дрон становится инструментом.
Кликни любую точку —
он спланирует путь и полетит туда.
Поиск A*, обход препятствий —
всё на собственном стеке.

Конечная цель —
инвентаризация склада.
Дрон, который летает между стеллажами,
считывает штрихкоды
и возвращается на базу — полностью автономно.

Но прежде чем сканировать что-либо,
нужно решить задачу навигации.
Дрон должен безопасно летать
в узких, загромождённых пространствах,
не врезаясь в стены и не теряя позицию.

Именно об этом это демо.
Не финальный продукт —
а фундамент.
Исследование, картография, полёт из точки в точку.

Стек — ROS 2, автопилот PX4
и Gazebo для симуляции.
Всё, что вы видите, работает в симуляторе —
физика, сенсоры, динамика полёта —
всё смоделировано.

Код исследования и планирования
написан с нуля.
Без фреймворка Nav2 для этой части.
Собственное обнаружение фронтиров, планирование A*,
pure pursuit для следования по пути.
Я хотел понять каждый слой.

Это Phase 0.
Дрон умеет исследовать, строить карту,
лететь в любую достижимую точку
и возвращаться на док-станцию
с точной посадкой по ArUco-маркеру.

Дальше — автономное исследование.
Дрон сам облетит незнакомое пространство и построит карту,
затем сканирование штрихкодов и навигация по проходам.
Спасибо что посмотрели.
Если тема интересна —
буду выкладывать ещё по ходу проекта.
```

#### Текст поста — вариант B (для второго аккаунта)

**Английский (публикуем):**

**Заголовок:**
> What happens when you drop a drone into an unknown space with no prior map?

**Текст:**
> It figures it out.
>
> LiDAR scans the room, SLAM builds a 2D map on the fly, and a frontier algorithm picks where to explore next. No waypoints, no manual control.
>
> Once the space is mapped, I click a point — the drone plans a path with A* and flies there. After that, it returns to its dock guided by an ArUco marker.
>
> All built from scratch on ROS 2 + PX4 + Gazebo. No Nav2 — custom exploration, planning, and control.
>
> This is the first step toward a warehouse inventory drone. Autonomous navigation comes before barcode scanning.
>
> What's the hardest part of indoor drone flight in your opinion?
>
> #Robotics #ROS2 #SLAM #Drones #BuildInPublic

**Русский перевод (для меня):**

> Что будет если запустить дрон в незнакомое помещение без карты?
>
> Он разберётся сам.
>
> LiDAR сканирует комнату, SLAM строит 2D-карту на лету, а алгоритм фронтиров выбирает куда лететь дальше. Без вейпоинтов, без ручного управления.
>
> Когда пространство исследовано, я кликаю точку — дрон строит маршрут через A* и летит туда. После этого возвращается на док-станцию по ArUco-маркеру.
>
> Всё написано с нуля на ROS 2 + PX4 + Gazebo. Без Nav2 — собственное исследование, планирование и управление.
>
> Это первый шаг к складскому дрону-инвентаризатору. Автономная навигация идёт перед сканированием штрихкодов.
>
> Что по-вашему самое сложное в полёте дрона внутри помещений?

#### Субтитры к видео — вариант B (для второго аккаунта, English)

```
What if a drone could explore
a space it has never seen before

No map loaded
No flight path programmed
Nothing

Just a LiDAR sensor
and an algorithm that decides
where to go next

It's called frontier exploration
The drone finds the boundary
between what it knows and what it doesn't
and moves toward the unknown

Every second the map gets bigger
SLAM takes raw laser data
and turns it into a floor plan
while the drone is still flying

When the room is mapped
you pick a destination
The drone plans a route with A-star
avoids obstacles
and gets there on its own

The end goal is warehouse stocktaking
A drone that flies aisle by aisle
scans every barcode on the shelves
and comes back with a full inventory report

But you can't read barcodes
if you can't even fly through a room
without crashing
So step one is navigation

Everything here is simulated
Gazebo handles the physics
PX4 runs the actual autopilot firmware
The drone doesn't know it's not real

The planner and explorer
are built from scratch
No navigation framework
just raw pathfinding and control loops

After reaching the goal
the drone flies back to its dock
An ArUco marker on the ground
guides the final precision landing

This is the starting point
Next comes autonomous room exploration
then barcode reading
and full warehouse missions

Thanks for stopping by
More updates coming soon
```

#### Субтитры к видео — вариант B (для второго аккаунта, Русский)

```
Что если дрон сможет исследовать
пространство которое никогда раньше не видел

Никакой загруженной карты
Никакого запрограммированного маршрута
Ничего

Только LiDAR-сенсор
и алгоритм который решает
куда лететь дальше

Это называется frontier exploration
Дрон находит границу
между тем что он знает и тем что нет
и движется в сторону неизвестного

Каждую секунду карта становится больше
SLAM берёт сырые лазерные данные
и превращает их в план помещения
пока дрон ещё в воздухе

Когда комната отсканирована
ты выбираешь точку назначения
Дрон строит маршрут через A-star
обходит препятствия
и добирается сам

Конечная цель это инвентаризация склада
Дрон который летает проход за проходом
сканирует каждый штрихкод на полках
и возвращается с полным отчётом

Но ты не прочитаешь штрихкоды
если не можешь даже пролететь через комнату
не врезавшись
Поэтому первый шаг это навигация

Всё здесь работает в симуляции
Gazebo отвечает за физику
PX4 запускает настоящую прошивку автопилота
Дрон не знает что он не настоящий

Планировщик и исследователь
написаны с нуля
Без навигационного фреймворка
только чистый поиск пути и контуры управления

После достижения цели
дрон летит обратно на док-станцию
ArUco-маркер на полу
направляет финальную точную посадку

Это отправная точка
Дальше автономное исследование комнат
потом чтение штрихкодов
и полноценные складские миссии

Спасибо что заглянули
Скоро будет больше
```

---

### Пост 2 — Видео Explore Mission

**Английский (публикуем):**

**Заголовок:**
> Autonomous Drone Navigation: Click a Point, Watch It Fly

**Текст:**
> Building an autonomous indoor drone from scratch using ROS 2, PX4, and Gazebo simulation.
>
> What you're seeing: the drone first explores an unknown room using frontier-based exploration (Yamauchi algorithm), builds a real-time 2D SLAM map, and then I click any reachable point on the map — the drone plans a path with A* and flies there autonomously, avoiding obstacles.
>
> Tech stack:
> - ROS 2 Humble + CycloneDDS
> - PX4 SITL autopilot
> - Gazebo Harmonic simulation
> - slam_toolbox for online SLAM
> - Custom frontier exploration + A* path planner
> - Offboard velocity control via twist_mux
>
> This is Phase 0 of a warehouse inventory drone — the goal is a fully autonomous system that navigates aisles, reads barcodes, and returns to dock.
>
> All code is custom. No Nav2 for exploration — raw frontier detection, scoring, and path planning.
>
> #ROS2 #PX4 #Drones #SLAM #Robotics

**Русский перевод (для меня):**

> Строю автономный дрон для помещений с нуля на ROS 2, PX4 и Gazebo.
>
> На видео: дрон исследует неизвестную комнату по алгоритму фронтиров (Yamauchi), строит 2D SLAM-карту в реальном времени, затем я кликаю любую достижимую точку на карте — дрон планирует путь через A* и летит туда автономно, обходя препятствия.
>
> Стек: ROS 2 Humble + CycloneDDS, PX4 SITL, Gazebo Harmonic, slam_toolbox, собственный frontier exploration + A*, offboard управление через twist_mux.
>
> Это Phase 0 складского дрона-инвентаризатора — конечная цель: автономная система, которая летает по проходам, считывает штрихкоды и возвращается на базу.
>
> Весь код написан с нуля. Без Nav2 — собственное обнаружение фронтиров, scoring и планирование пути.

---

## 2. Рекомендации по съёмке видео

1. **Длительность:** 45–90 секунд. LinkedIn автовоспроизводит видео в ленте — первые 3 секунды решают, остановится ли зритель.
2. **Первый кадр:** сразу дрон в полёте + карта строится. Не начинай с терминала или загрузки.
3. **Формат:** квадрат (1080×1080) или вертикаль (1080×1350) — занимает больше места в ленте, чем 16:9.
4. **Субтитры:** обязательно — 80% зрителей смотрят без звука. Крупный белый текст с чёрной обводкой.
5. **Запись:** OBS Studio, захват окна RViz2. Presentation mode уже показывает 4 панели (Gazebo Scene, камеры, SLAM-карта) — идеально для демо.
6. **Структура видео:**
   - 0–3 сек: дрон летит, карта появляется (хук — зацепить внимание)
   - 3–15 сек: ускоренное исследование (×4 скорость)
   - 15–25 сек: карта готова, клик на точку в RViz2
   - 25–40 сек: дрон летит к цели, вид с бортовой камеры
   - 40–45 сек: "reached goal" — текст с результатом

---

## 3. Стратегия публикаций

### Главный принцип: Build in Public (строй на виду)

Не один пост-выстрел, а серия. Люди подписываются на историю, а не на разовый результат.

### Контент-план на 6 недель

| Неделя | Тема поста | Формат |
|--------|-----------|--------|
| 1 | "I gave my drone zero information about the room" — видео goto (3 мин, субтитры) | Видео + текст |
| 2 | "Click a point, watch it fly" — видео explore | Видео + текст |
| 3 | Технический разбор: как работает frontier exploration | Карусель (PDF-слайды, 8–10 страниц) |
| 4 | "What I learned from 50 failed SLAM attempts" — уроки из ошибок | Текст + 1 картинка (до/после) |
| 5 | Сравнение: первый полёт vs текущий (side-by-side) | Видео сравнение |
| 6 | "The 3 hardest problems in indoor drone navigation" | Текст + карусель |

### Время публикации

- **Для EU/US аудитории:** вторник–четверг, 8:00–10:00 утра по целевому часовому поясу (EST или CET)
- **Для РФ аудитории:** вторник–среда, 9:00 MSK
- Не публикуй в выходные — охват на 40–60% ниже

### Хук — первые 2 строки решают всё

LinkedIn обрезает текст после ~210 символов. Первые 2 строки должны заставить нажать "...ещё".

Примеры хуков (английский):
- "I gave my drone zero information about the room. 60 seconds later, it built this map."
- "Most robotics demos are scripted. This one isn't."
- "What happens when you drop a drone into an unknown space with no prior map?"
- "I've crashed this drone 200+ times in simulation. Here's what I learned."

### Вовлечение аудитории (честное)

- **Вопрос в конце каждого поста** — "What would you explore next?" / "Which feature should I add?" / "Have you tried SLAM in confined spaces?"
- **Отвечай на каждый комментарий в первые 2 часа** — алгоритм LinkedIn сильно поднимает посты с активной дискуссией
- **Попроси 5–10 знакомых прокомментировать в первый час** — именно комментарий (не лайк), это даёт maximum boost
- **Репостни в 2–3 группы LinkedIn** — ищи группы: ROS Community, Robotics & AI, Drone Technology

### Хэштеги

3–5 штук максимум. Больше 5 — алгоритм LinkedIn штрафует за спам.

Основные: `#ROS2` `#Robotics` `#SLAM` `#Drones` `#BuildInPublic`

### Оформление профиля

- **Headline (подзаголовок):** "Robotics Engineer | Building autonomous drones with ROS 2 & PX4"
- **Featured section (закреплённое):** закрепи лучшее видео — оно показывается вверху профиля
- **About (о себе):** 2–3 предложения о проекте + ссылка на GitHub (если репозиторий публичный)
- **Фото:** профессиональное, не аватарка — профили с фото получают в 14 раз больше просмотров

### Кросс-постинг (другие площадки)

| Площадка | Формат | Особенности |
|----------|--------|-------------|
| Twitter/X | Короткое видео + 2–3 предложения + хэштеги | Быстрый viral, robotics-комьюнити активно |
| YouTube Shorts | Вертикаль 60 сек | Алгоритм продвигает новичков, хорошо для discovery |
| TikTok | Вертикаль 60 сек | Неожиданно большое tech-комьюнити |
| Reddit | Текст + видео/GIF | r/ROS, r/robotics, r/drones — технический тон, не маркетинговый |
| Habr | Статья на русском | Для РФ-аудитории, глубокий технический разбор |

---

## 4. Метрики успеха

Через 6 недель оценить:

| Метрика | Цель |
|---------|------|
| Просмотры видео (LinkedIn) | >1000 на лучшем посте |
| Подписчики | +50–100 за 6 недель |
| Комментарии | >10 на каждом видео-посте |
| Входящие сообщения | хотя бы 2–3 релевантных контакта |
| Кросс-платформа | хотя бы 1 площадка кроме LinkedIn активна |

Если метрики ниже — пересмотреть хуки, время публикации и формат (карусели часто дают больше охвата чем видео).
