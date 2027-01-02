# Body motion and surface routes (UE 5.9)

Текущий расчёт сил и моментов, интерфейс желаний, контакты и испытания —
в [описании исполнителя движения](BeholderDynamics.md). Углы, времена и
модели нагрузок ниже относятся к указанным контрольным сборкам. Требования
к движению приведены в [movmetnt.md](../movmetnt.md), порядок сравнения с
`leadB` — в [проверках движения](MovementChecks.md#ориентиры-по-кадрам).

## Double pivot on reinforced sheets (leadB)

`9` / `G` and the thin sheet on `T` use `BeholderPierce=12`. The planner
selects the double pivot at a rating of at least 10, then checks actual
contact capacity at every sample. Ordinary sheets retain the earlier
transfer. Failure of a required paired flight rejects the double pivot.

On the +X approach the thrust pair 0/2 releases at 44°. Pair 4/6 alone
holds until 5/7 seats at 246°. Reach starts at the measured mid-plane
(180°); the old pair releases at 254°. Only 5/7 supports the coast past
270°. The farther 1/3 pair seats at 342° and braking ends at the walking
position at 360°. Return exchanges the two faces and reverses rotation.
The slots rotate with the approach direction on T.

The roll leads the centre. Compare published pitch at the same position
on the measured semicircle, rather than at the same time or animation
frame. `check_edges.py` fits the centre path and interpolates the pitch at
departure, then 54°, 90°, 109°, 129° and 154° in both directions. The wrist and
socket handles shorten as the shafts straighten. The end directions and
the swept clearance checks still apply to every segment.

This is inverse dynamics: the angular clock specifies the requested
acceleration. During thrust the rear reactions point toward a position
0.7 shell radii above the centre in the departure frame. The pivot claws
must supply the remaining force and torque. The fitted path is not a
free-running rigid-body simulation.

For a transverse departure on the upper face, carry the centre another
25 cm along the arc after the old pair clears, and land the braking pair
25 cm deeper. During the next ground step remove the 8 mm embed from
the wrist offset as the claws leave their punctures.

Rendered 24 cm sheet, isolated fixed 20 Hz: 52.50 s round trip versus
55.35 s on vaultI. In frame 03 the maximum side-view distance from the
socket-to-wrist line fell from 11.22 to 2.65 cm for the withdrawing pair
and from 3.77 to 1.43 cm for the loaded pair. In frame 06 the loaded
pair bent 9.91 cm instead of 29.56 cm; the reaching pair bent 12.21 cm
instead of 7.52 cm to clear the underside. At the
nearest centre positions for frames 03 / 04 / 06 / 10 (within 0.46 cm),
pitch changed from 49.0° / 90.6° / 150.1° / 320° to 69.2° / 120.3° /
225.8° / 342°. The camera captures the first crossing, which can be one
sample later. Measured coast errors were 0.85° down and 1.01° up, with
no sampled slip. The cruise speed comparison uses 0.3 s windows.
See the [22 frames](../to_work/leadB/Overview.jpg), [tracking camera
comparison](../to_work/leadB/Compare.jpg) and [side views](../to_work/leadB/Side.jpg).

The 206 m T run reached X13661.85 in 668.15 game seconds at 20 Hz.
All 797 road swings matched vaultI. The shortened finish at 3 Hz, the
shifted 30 cm and standard 24/36 cm sheets, Ctrl+1–5, 90 Hz, blocked,
weak and lost grips, cases 12–35 and stands 5–9 passed in isolation.
The main editor was reopened with leadB and Play off. Archive:
`Saved/Lead_f6a5d0fec23b4f919a7d971d5dae7cef/`.

The native planner uses the existing `RequestNavigate` interface. A travel
limit above 20 cm selects the continuous ground gait. The default 80 cm
is a ceiling on travel, not a promise that a leg can reach an 80 cm gap.
`BeholderAutoSurface` specifies a body-centre destination. To request a
particular terminal face use `BeholderSurface` and point the target's
local +Z away from the supporting material. A wall or ceiling still needs
`BeholderPierce=<strength>` on its collision component.

## Play controls

**`T` или `7` — [трасса из 27 желаний](BeholderDynamics.md#очередь-желаний-на-трассе-t).**
Выбрать темп до запуска трассы или во время расстановки лап:

| В новом Play без поля | Что смотреть на прямой |
|---|---|
| `T` | Темп 4 по умолчанию: шаг → быстрый шаг → рысь → бег → галоп и обратно. При полном отрыве число опор равно нулю. |
| `Ctrl+0` → `T` или `Ctrl+4` → `T` | «Авто» и «Преследование» разрешают те же пять походок на прямой. |
| `Ctrl+3` → `T` | Только шаг и быстрый шаг, на земле остаются не меньше двух лап. |
| `Ctrl+1` или `Ctrl+2` → `T` | Осторожный или обычный шаг по поверхности. |

В [верхней панели](../to_work/trailPaceH/T.jpg) третья строка показывает **текущую походку**, горизонтальную
скорость центра масс, число и номера опор. При нуле опор во время галопа
видно «Полёт между шагами». «Темп» внизу — выбор режима, а не измерение.

Проверить надпись **«Телекинез: ВЫКЛ»** после расстановки лап. При включённом
поле или отказе расчёта прямой используется обычный путь по поверхности.
На 20 м начинается [переход к ступеням без остановки](BeholderDynamics.md#как-передаётся-движение-на-20-м).
На ступенях движение выбирается по рельефу. На подходящем
ровном настиле [совместный шаг возобновляется](BeholderDynamics.md#совместный-шаг-на-t-в-flowfeeta).

Где это видно при обычном `T` без поля:

- После ворот на 28,4 м Бехолдер разгоняется к разрыву. На дальнем берегу
  он продолжает шаг с тех лап, которые вернулись на пол.
- Около 44,8 м [плитка проваливается под нагруженной лапой](BeholderDynamics.md#срыв-нагруженной-кисти-на-ходу).
  Остальные три удерживают корпус. Лапа 0 находит опору на 10 см ниже.
  При [торможении на четырёх захватах](BeholderDynamics.md#торможение-на-четырёх-захватах-в-risegripx)
  корпус освобождает место для шага. Сначала поднимается лапа 6, затем
  [лапа 0 проходит над краем](BeholderDynamics.md#выход-с-нижнего-настила-в-risegripd).
  На 46 м должна появиться цель **9 из 27**.
- На 53 м цели **10–13** ведут [по боку блока и под него](#поворот-на-толстом-блоке),
  затем обратно наверх. На стенке корпус перевёрнут, под блоком снова стоит прямо.
- Около 59,8 м при [смене походки](BeholderDynamics.md#повтор-лапы-2-на-5983-м)
  между взмахами лапы 2 поднимается лапа 0.
- После спуска на 80,4 м [разгон начинается с места посадки](BeholderDynamics.md#передача-на-96-м-в-flowfeeta).
  На 96 м корпус входит на дорогу на ходу. [График взмахов и скорости](../to_work/flowFeetA/Course.svg).
- На 126,4–137,1 м Бехолдер [обходит стену](BeholderDynamics.md#два-прохода-мимо-стены-в-risegripx).
  На выходе появляется цель **26 из 27**. [Вид сверху](../to_work/riseGripX/Steps.svg).

На `T` клавиша `O` переключает скорость просмотра ×1 ↔ ×0,25. `C` переключает
[сопровождение корпуса](BeholderDynamics.md#плавный-ход-между-точками)
и свободный полёт. `T` начинает трассу заново, `Backspace` возвращает на арену.

**`/` — быстрый шаг, `Shift+/` — [от шага до галопа](#от-шага-до-галопа)** на прямой 50 м.

Для [длинного шага](BeholderDynamics.md#шаг-и-передача-веса-в-cadence) выбрать
`1` в новом Play. На прямой в [походке 4+4](BeholderDynamics.md#ходьба-44-в-quart)
кисти 0/2/4/6 переносятся по очереди, 1/3/5/7 остаются в резерве.
Следить за сменой несущей диагонали: во время передачи веса корпус
продолжает двигаться.
В консоли UE `beholder.WalkSpeed` показывает желаемую скорость длинного
шага в м/с, `beholder.LegForceRate` — предел изменения усилия одной лапы
в Н/с. В `cadence` исходный запрос — 2 м/с при 3 500 Н/с. Фактический
темп зависит от опор, времени переноса кистей и торможения перед целью.
[Как измерить среднюю скорость на T](MovementChecks.md#скорость-ходьбы-на-трассе-t).
Чтобы поменять параметр на ходу, добавить значение через пробел,
например `beholder.WalkSpeed 0.6` или `beholder.LegForceRate 2000`.

### Отдельное окно и режим rt

Из корня проекта запустить `tools\BeholderStands.cmd` для отдельного
окна 1280 × 720. Для облегчённой отрисовки использовать
`tools\BeholderStands.cmd fast`. Оба режима действуют только в запущенном
процессе. В окне работают те же клавиши стендов.

Для сравнения задержек на одном маршруте запустить
`tools\BeholderStands.cmd rt` либо `tools\BeholderStands.cmd fast rt`.
Ключ `rt` задаёт `r.Visibility.TaskSchedule 0` для расчёта видимости в
потоке отрисовки. Сравнивать с тем же вариантом запуска без `rt`.

`tools\BeholderStands.cmd warm` переносит создание резервных рабочих
потоков UE на запуск процесса (`-TaskGraphUseDynamicThreadCreation=0`).
Это позволяет исключить создание такого потока во время шага ценой
дополнительной работы при запуске. Ключи `warm`, `fast` и `rt` можно
сочетать в любом порядке. Чтобы измерить эффект одного ключа, менять
только его. Результаты для изолированного PIE приведены в
[профилях потока отрисовки](BeholderDynamics.md#видимость-и-ожидание-потоков).

### Точки желаний на отдельных стендах

Верхняя панель показывает номер текущей цели, её название, расстояние по прямой
от центра корпуса и состояние стенда. Линия от номера указывает на желаемое
положение центра, а не на место постановки когтя. Если цель вне кадра,
расстояние остаётся на панели. При совпадении меток виден номер текущей цели.

Жёлтая метка — текущая цель, белая — следующая, зелёная — пройденная,
красная — остановка из-за отказа. Оранжевая метка при перехвате под плитой
означает, что Бехолдер удержался, но исходную цель не достиг.
Жёлтые строки `MOV-…` над нижней панелью показывают [временные ограничения движения](MovementFallbacks.md).

| Клавиша | Порядок точек |
|---|---|
| `2` | Одна точка «За ступенями» в 8,4 м от старта. Промежуточных остановок на плитах нет. |
| `3`, `8` / `F`, `0` | Потолок, бок блока или верх уступа, затем возврат к старту. |
| `9` / `G` | Под плиту → на 1,2 м влево → обратно к краю → наверх. |
| `6` / `R` | Рассчитанное место остановки после качения. |
| `L` (Д) | [«Лианы»](BeholderDynamics.md#раскачивание-под-потолком): дальний берег в 15 м от старта. Разрыв 12,1 м, потолок с метровыми делениями. Боковая камера следует за корпусом только по горизонтали. Под шкалой цели видны фаза, номера опор и переносимых лап. |
| `J` (О) | [Поворот и пять прыжков](#поворот-и-прыжки). Положение корпуса и цель показаны на отдельной схеме. |
| `P` (З), `Shift+P`, `Ctrl+P`, `Ctrl+Shift+P` | [Разрыв, серия, диагональ и поворот в серии](#горизонтальные-прыжки). |
| `[` (Х), `]` (Ъ) и те же клавиши с `Shift` | [Прыжки с места и с разбега](#дальность-прыжка). |
| `,` (Б), `.` (Ю), `Shift+,`, `Shift+.`, `Ctrl+.` | [Прыжок после ходьбы, серия 50 м, площадки, преграды и разрывы](#с-шага-в-прыжок). |
| `Ctrl+,`, `Ctrl+Shift+,` | [Сменить цель во время шага, прыгнуть и снова идти](#шаг-прыжок-и-снова-шаг). |
| `/`, `Shift+/` | [Пройти 50 м шагом или разогнаться до галопа](#от-шага-до-галопа). |
| `U` | Центр разворота на месте. Расстояние может быть нулевым до завершения поворота. |
| Остальные отдельные стенды | Одна цель движения. На `I` точка показывает конец бокового хода, а не противника. |

### Горизонтальные прыжки

На `Lvl_ThirdPerson` запустить Play, щёлкнуть в игровом окне и дождаться
стойки. Выбрать стенд клавишей или ввести команду в консоли. Начальная
высота центра шара — 2,67 м, на [стенде 32](#дальность-прыжка) и
[при подходе шагом](#с-шага-в-прыжок) — 1,05 м.
Пока идёт **«Расчёт толчка и посадки»**,
Бехолдер держит стойку. Дальше видны один присед и прыжок без переворота.
Нижние лапы 0/2/4/6 меняются ролями в зависимости от направления.
Верхняя четвёрка остаётся в гнёздах.

| Клавиша | В консоли UE | Что наблюдать |
|---|---|---|
| **`P`** | `beholder.Stand 24` | Две плиты 6 × 5,2 м на одной высоте. Между оранжевыми кромками 3 м. При освобождении передних лап обе пары наклонены назад. На бирюзовой плите первыми касаются 4/6. Когда встают 0/2, обе пары наклонены вперёд. |
| **`Shift+P`** | `beholder.Stand 25` | Три прыжка за 13 м на сплошной дорожке. Между прыжками корпус проходит над теми же четырьмя захватами. Разгон начинается ещё до конца сжатия лап. На панели «Отрыв» скорость растёт от прыжка к прыжку. Деления нанесены через метр. |
| **`Ctrl+P`** | `beholder.Stand 26` | Диагональ от гнезда 2 к 4 через разрыв 3 м. На старте и финише корпус повёрнут на 45°. Лапа 2 даёт самый большой толчок, лапа 4 принимает наибольший тормозящий импульс. Видны промежуточные фазы на трёх опорах. |
| **`Ctrl+Shift+P`** | `beholder.Stand 30` | Три полёта по дуге: 0°, 8°, 16°. Направление меняется на опорах. На финише корпус снова смотрит в исходную сторону. Чтобы видеть смещение вбок, нажать `C` и поднять камеру. |
| Через консоль | `beholder.Stand 27` | Прыжок боком: корпус развёрнут на 90° к направлению полёта. |
| Через консоль | `beholder.Stand 28` | Прыжок назад: корпус развёрнут на 180°. |
| Через консоль | `beholder.Stand 29` | Косой прыжок с доворотом корпуса с 23° до 35°. |
| Через консоль | `beholder.Stand 31` | Между плитами стоит преграда высотой 1,55 м. Сравнить высоту полёта с `P`. |

Все эти стенды запускаются на **обычной скорости (×1)**, включая отрыв и весь
полёт. **`O`** (русская **Щ**) включает замедление вручную, повторное
нажатие возвращает обычную скорость. Текущий множитель виден рядом со
счётчиком прыжков.

После последнего касания видно одно сжатие, затем плавный выход в стойку
на высоте 1,05 м без подскока и отката.
`C` переключает боковую камеру и свободный полёт. `Backspace` возвращает
на арену. После расстановки лап поле выключено на весь опыт.

На панели **«По ходу»** показаны горизонтальная скорость и ускорение центра
масс. **«Отрыв»** запоминает скорость последнего отрыва. Ниже видны наибольшее
сжатие среди лап, общий запас пружин, накопленные возврат и потери.
**«Полёт»** на финише показывает горизонтальный путь центра шара от отрыва
до первого касания. Для серии это путь в последнем полёте. Если до толчка
нет безопасной посадки, Бехолдер остаётся на месте. При срыве в полёте панель
сообщает о прерывании попытки.

В [покадровом повторе](../to_work/arcJumpC/Replay.html) сразу открыта
диагональ. Кнопки «Толчок · три опоры» и «Приём · три опоры» показывают
смену роли одной лапы. Для сравнения выбрать «Серия по дуге» и перейти от «1. Касание» к
«1. Четыре опоры», «1. Нижняя точка» и «2. Отрыв». Справа показаны
реакции отдельных лап. На виде сверху бирюзовая метка показывает
разворот корпуса, жёлтая стрелка — курс центра масс. Жёлтые точки на графике отмечают минимумы
скорости центра масс, в том числе между кадрами. Щелчок по графику
выбирает ближайший кадр. Стрелки меняют кадр по одному.

[Кадры UE](../to_work/arcJumpC/Bounds.jpg) · [Импульсы и скорость](../to_work/arcJumpC/Flight.svg) · [Как устроен прыжок](BeholderDynamics.md#кошачьи-прыжки) · [Результаты `arcJumpC`](BeholderDynamics.md#проверка-arcjumpc) · [Как проверить отрыв и посадку](MovementChecks.md#горизонтальные-прыжки)

#### Дальность прыжка

| Клавиша | В консоли UE | Что наблюдать |
|---|---|---|
| **`[`** | `beholder.Stand 32` | С места из обычной стойки. Передние кисти вынесены вперёд. Разрыв 1,5 м, финиш в 4,1 м от старта. |
| **`Shift+[`** | `beholder.Stand 33` | С места из высокой стойки. Разрыв 3,5 м. |
| **`Shift+]`** | `beholder.Stand 40` | Два разгонных прыжка на серой плите, затем через разрыв 4,5 м. |
| **`]`** | `beholder.Stand 41` | После двух разгонных прыжков через 5 м. Сравнить скорость трёх отрывов. Остановка на отметке 15 м. |

Для сравнения выбрать номер в строке нужной ширины: например,
`beholder.Stand 34` и затем `beholder.Stand 39` для разрыва 4 м.
Пока на панели «Расчёт толчка и посадки», Бехолдер стоит на четырёх
лапах. При отказе до приседа видна надпись «Нет безопасной посадки»
или «Нет безопасной серии». `Backspace` возвращает на арену и во время расчёта.

| Разрыв | С высокой стойки | С разбега |
|---|---:|---:|
| 3,5 м | 33 | 38 |
| 4 м | 34 | 39 |
| 4,5 м | 35 | 40 |
| 5 м | 36 | 41 |
| 6 м | 37 | 42 |

У одиночного прыжка с высокой стойки до края 1,5 м, у серии — 8,5 м.
Оранжевые полосы отмечают края. В серии оба первых приёма проходят
на ближней плите. На дальней плите сначала касаются передние лапы,
затем задние. Сравнивать с шириной разрыва надо показание **«Полёт»**,
а не расстояние от старта до остановки.

На [стендах дальности](BeholderDynamics.md#дальность-и-нагрузка) действуют
те же клавиши `O` и `C`, что и на `P`. Чтобы увидеть обе кромки при
освобождении лап, включить замедление до третьего толчка.

В [повторе семи манёвров](../to_work/longJumpA/Replay.html) сразу открыт
разбег к разрыву 5 м. Для сравнения выбрать «3. Отрыв», «3. Касание» и
«3. Четыре опоры». Над плитами отмечен путь центра шара в полёте, под ними —
ширина разрыва. Справа видны реакции на кисти. [Кадры UE](../to_work/longJumpA/Bounds.jpg) ·
[Дальность и скорость](../to_work/longJumpA/Flight.svg).

#### С шага в прыжок

В Play на `Lvl_ThirdPerson` выбрать стенд клавишей или по номеру.
Для разбега шагом нажать **`,`** (клавиша **Б**). Следить за широкой
бирюзовой полосой в 2 м от старта. Здесь заканчивается восьмой шаг:
четыре кисти стоят на плите, а шар продолжает двигаться вперёд и
опускается для толчка. На панели **«По ходу»** скорость остаётся ненулевой.

| Клавиша | В консоли UE | Что наблюдать |
|---|---|---|
| **`,`** | `beholder.Stand 43` | Восемь шагов, один прыжок через разрыв 1,30 м. Остановка в 6,10 м от старта. |
| **`Shift+,`** | `beholder.Stand 44` | Три прыжка за 13 м. Высоты четырёх площадок относительно старта: 0, +30, −15 и +15 см. |
| **`.`** (клавиша **Ю**) | `beholder.Stand 45` | 11 прыжков подряд на дорожке 50 м. Деления через метр, оранжевые — через пять. Следить за счётчиком посадок и скоростью отрыва. |
| **`Shift+.`** | `beholder.Stand 46` | На сплошной плите три преграды высотой 75, 115 и 155 см. Следить за выносом задних лап над каждой. |
| **`Ctrl+.`** | `beholder.Stand 47` | Площадки на одном уровне, разрывы 1,5, 2 и 2,5 м. Сравнить с теми же разрывами на стенде 44. |

Время до первого движения включает подготовку всего манёвра. Для осмотра
стыка или посадки нажать `O` до нужного события. Повторное нажатие
возвращает ×1. `C` переключает камеру, `Backspace` возвращает на арену.

В [повторе пяти стендов](../to_work/strideJumpD/Replay.html) выбрать
«Шаг 8 · лапа 6» → «Начало толчка» → «Присед» → «1. Отрыв».
Справа от скорости центра масс указана скорость шара. Сравнить смещения
кистей от гнёзд на «1. Освобождение» и «1. Четыре опоры». В «Серии 50 м»
номер прыжка открывает его отрыв. Кнопки под номерами показывают пять
событий этого прыжка. Стрелки `←` и `→` меняют кадр, `Home` и `End`
переносят к началу и концу записи.

[Кадры UE](../to_work/strideJumpD/Bounds.jpg) · [Скорость и дальность](../to_work/strideJumpD/Flight.svg) · [Результаты `strideJumpD`](BeholderDynamics.md#проверка-stridejumpd)

#### Шаг, прыжок и снова шаг

На `Lvl_ThirdPerson` запустить Play. Клавиша `,` соответствует **Б**.

| Клавиши | В консоли UE | Начало движения |
|---|---|---|
| **`Ctrl+,`** | `beholder.Stand 48` | Обычный шаг прямо. |
| **`Ctrl+Shift+,`** | `beholder.Stand 49` | Шаг к цели с поворотом на 8°. Новая команда поступает ещё во время поворота. |

Первоначальная цель ходьбы в 1,15 м. На первом взмахе цель меняется:
Бехолдер завершает перенос поднятой лапы, в 1,30 м от старта переходит
к толчку и прыгает через разрыв шириной 90 см. В 5,10 м он снова идёт
шагом. Остановка — в 6,50 м. Следить за лапами и скоростью **«По ходу»**.
`O` замедляет показ и возвращает ×1, `C` переключает камеру,
`Backspace` возвращает на арену.

Чтобы выбрать другую фазу шага на стенде 49, перед запуском ввести
`beholder.JumpFromWalkCm 15` для смены цели на четырёх опорах. Для смены
на взмахе лапы 0, 6, 2 или 4 использовать соответственно `6`, `9`, `18` или `24`.
Вернуть исходный порог: `beholder.JumpFromWalkCm 2`. Это расстояние
от старта до предъявления запроса, не место отрыва.
[Как задаётся цель](BeholderDynamics.md#смена-желания-на-ходу).

В [покадровом повторе](../to_work/linkWalkD/Replay.html) кнопки **«До команды»**
и **«После команды»** открывают соседние кадры одного взмаха. Сравнить
**«Передача шагу»** и **«Первый взмах»**: после амортизации шар движется
вперёд ещё на четырёх опорах, затем поднимается лапа 4.
[Кадры UE](../to_work/linkWalkD/Bounds.jpg) · [Графики скорости](../to_work/linkWalkD/Flight.svg) · [Измерения](BeholderDynamics.md#проверка-linkwalkd).

#### От шага до галопа

В Play на `Lvl_ThirdPerson` нажать клавишу `/` рядом с правым `Shift`.
Оба стенда начинаются с расстановки четырёх нижних лап на ровной плите.
Пока видна надпись «Расчёт шагов и торможения», Бехолдер стоит на старте.

| Клавиши | В консоли UE | Задание |
|---|---|---|
| **`/`** | `beholder.Stand 50` | Пройти 50 м шагом. Запрошено 2 м/с. Следить за тем, как одна лапа уже поднимается, пока другая заканчивает взмах. |
| **`Shift+/`** | `beholder.Stand 51` | Разогнаться на той же прямой и остановиться у той же цели. Запрошено 2,4 м/с, разрешены все [пять походок](../movmetnt.md#перекрытие-взмахов). |

Вверху — текущая походка, скорость центра масс вдоль трассы, пройденное
шаром расстояние и число опор. Внизу — сжатие, запас, возврат и потери
энергии. Чтобы рассмотреть короткую смену диагоналей через одну опору или
полный отрыв, нажать `O`. Ещё раз `O` возвращает ×1. `C` переключает
камеру, `Backspace` возвращает на арену.

[Покадровый повтор](../to_work/fleetA/Replay.html) · [Сравнение скорости и опор](../to_work/fleetA/Stride.svg) · [Кадры UE](../to_work/fleetA/Bounds.jpg) · [Измерения](BeholderDynamics.md#скорость-на-прямой-в-fleeta).

### Поворот и прыжки

В Play на `Lvl_ThirdPerson` нажать **`J`** (русская **О**) или ввести
`beholder.Stand 23`. [Шесть эпизодов](../to_work/streamShowA/Show.jpg)
идут по порядку. Для каждого Бехолдер заново
расставляет лапы. После остановки видна секунда удержания; стена и потолок
исчезают только вместе с завершившим опыт экземпляром.

1. **Смена курса на шаге.** Цель уходит в сторону, когда лапа уже в переносе.
2. **Прыжок на месте.** Проследить за приседом, толчком, отрывом и амортизацией.
3. **Прыжок вперёд.** Центр выходит на 20 см вперёд к концу амортизации и доводки.
4. **Захват стены.** К четырём нижним опорам добавляются две верхние кисти.
5. **Захват потолка.** В конце работают все восемь лап.
6. **Смена цели в полёте.** За время без опор цель смещается с `(20, 0)` на
   `(12, 6)` см от старта. Новый курс на 4° Бехолдер доводит после торможения.

Слева показаны номер опыта, фаза, нагруженные опоры и координаты цели
относительно стартовой стойки. Справа бирюзовая точка отмечает центр
корпуса, ромб — цель, белая точка — прежнюю цель. В первом и шестом опытах
схема показывает вид сверху и угол поворота, в остальных — вид сбоку
и высоту относительно старта. При ширине окна меньше 610 пикселей остаются
текстовые показания.

На стенде `J` **`O`** (русская **Щ**) переключает скорость просмотра по кругу:
**авто** → **замедление** → **обычная** → **авто**. В авто замедляются
отрыв и полёт, в замедленном режиме — ещё и ход, толчок и посадка.
Множитель вверху зависит от частоты кадров. Расстановка лап и удержание
идут в исходном темпе. Выбор сохраняется между эпизодами показа.
Нажать `J` ещё раз для повтора с начала, `C` для смены камеры,
`Backspace` для возврата на арену. [Управление полем](#управление-полем-и-выбор-стенда).
[Удары по манекену](#arena-and-training-target-ue-59) назначены отдельно.

### Управление полем и выбор стенда

**K (Л) — телекинез.** В новом Play после первой постановки лап поле по умолчанию
отключено. Нажать один раз, чтобы включить его у активного Бехолдера,
ещё раз — чтобы отключить. Удерживать клавишу не нужно.
Внизу экрана показано фактическое состояние: зелёное
**«Телекинез: ВКЛ»** или оранжевое **«Телекинез: ВЫКЛ»**.

В стойке, на ходу и в полёте переключение действует сразу. Выбор сохраняется
при смене стенда и возврате на арену до конца Play. Новый Бехолдер появляется
со сложенными лапами: надпись **«ВКЛ до опоры»** означает, что поле удерживает
его только до первой постановки лап. В этот момент ещё одно нажатие отменяет
ожидающее отключение. [Поведение при срыве и торможении](BeholderDynamics.md#срыв-и-диагностика).
Для проверки [прохождения без телекинеза](BeholderDynamics.md#прохождение-без-телекинеза)
выбрать `4` (разрыв) или `T` (вся трасса) в новом Play.
Для [серии перехватов](BeholderDynamics.md#основной-play-vinee) нажать `L` (Д)
в новом Play или ввести `beholder.Stand 22`. Сначала Бехолдер переносит
вес с пола на потолок и убирает нижние лапы. В проверенном проходе без поля
первый перехват начался примерно через минуту. На панели «Лианы» чередуются
«разгон», «вынос» и «смена пары». В конце серии появится «торможение».
[Как выглядит смена пары](../to_work/vineE/Vines.png).

Для проверки [отключения на ходу](BeholderDynamics.md#отключение-поля-во-время-быстрого-шага)
начать `T` с включённым полем и нажать `K` при переносе лапы на первой прямой.
Для [перехвата у кромки](BeholderDynamics.md#перехват-у-кромки) включить
поле на арене, нажать `9`, затем отключить поле клавишей `K`, когда корпус
уже за краем плиты, а две лапы ещё держатся сверху. Дополнительное нажатие
`K` во время падения подключает поле к торможению. Надпись **«Перехват ·
удержание»** означает, что Бехолдер погасил падение и вращение и держится
за плиту. Для нового захода нажать `9`, для возврата на арену — `Backspace`.

Focus the game viewport. The **top row** chooses a stand; either **Ctrl**
plus a digit selects speed without restarting it. Speed selection carries
over to the next stand in the same Play session. **Ctrl+6–9** are unused.

| Key | Stand | Console ID |
| --- | --- | --- |
| 1 | Straight speed test | 5 |
| 2 | Low steps | 6 |
| 3 | Wall and ceiling | 7 |
| 4 | [Разрыв 6,1 м: по потолку на дальний берег](BeholderDynamics.md#короткий-разрыв-и-восстановление-в-vinee) | 8 |
| 5 | Yellow tile | 9 |
| 6 / R | Roll | 10 |
| 7 / T | [Трасса по порядку желаний](BeholderDynamics.md#очередь-желаний-на-трассе-t) | 11 |
| 8 / F | [Внешний угол: со старта на стенку и обратно](#поворот-на-толстом-блоке) | 12 |
| 9 / G | Thin plate: full roll, 1.2 m left along the underside, back to the rim and up | 13 |
| 0 | High steps | 14 |
| Y | Turn while walking | 19 |
| U | Turn in place | 20 |
| I | Strafe facing a separate target | 21 |
| L | [Лианы: перехваты под потолком](../movmetnt.md#3-контакты-и-передача-нагрузки) | 22 |
| J | [Поворот и прыжки](#поворот-и-прыжки) | 23 |
| P | [Прыжок через разрыв 3 м](#горизонтальные-прыжки) | 24 |
| Shift+P | [Три прыжка с разгоном на 13 м](#горизонтальные-прыжки) | 25 |
| Ctrl+P | [Диагональ от гнезда 2 к 4](#горизонтальные-прыжки) | 26 |
| Через консоль | [Боком, назад и с доворотом](#горизонтальные-прыжки) | 27, 28, 29 |
| Ctrl+Shift+P | [Три прыжка по дуге](#горизонтальные-прыжки) | 30 |
| Через консоль | [Прыжок через преграду](#горизонтальные-прыжки) | 31 |

**Ctrl+0** selects automatic gait, **Ctrl+1–4** select cautious, normal,
fast and pursuit. **Ctrl+5** requests pursuit with a local ×5 multiplier.
Choosing 0–4 with Ctrl restores the configured multiplier. The boost
does not edit the body or the console override. **C** toggles the camera;
**Backspace** returns to the arena. `beholder.Stand` still uses the console
IDs above and 0 for the arena. Earlier test results refer to the IDs or
to shortcuts at the time of the run.

In free flight, prefer **right Ctrl**: the default spectator also binds
left Ctrl to its vertical movement axis.

`keysC` verification in UE 5.9: the main PIE input check opened all ten
stands by digit, matched their targets, switched speeds using both Ctrl
keys on the same body, carried mode 2 to the next stand and returned to
the arena with Backspace. Isolated rendered PIE confirmed the HUD's ×5
and restored ×3 readouts. At fixed 20 Hz with a 1× base, the gap took
47.00 s with Ctrl+5 versus 58.85 s with Ctrl+4 (46 swings each, zero
sampled slip). The multiplier is a request; joint and contact constraints
still limit speed. Archive: `Saved/Keys_cd2f3225f97f46c79f446dd219177641/`.

## Facing on level ground

Use **Y**, **U** or **I** in Play. The orange marker shows the travel
direction on Y, the desired bearing on U and the opponent on I.
The floor lines are 1 m apart. Use **C** for a free view or **Backspace**
to return to the arena.

В Blueprint из стойки вызвать `SetGaitFacing(Body, Mode, Focus)`. При
ответе `true` вызвать `RequestNavigate` (на этих стендах `StepLimit=80`,
`LiftLimit=12`, `Tolerance=0.1`). Режим задаётся для тела. В направленных
режимах главным становится передний глаз (+X). В `streamTurn` возможна
также [смена ориентации на ходу](BeholderDynamics.md#поворот-между-шагами).

* `Travel` follows the ground path, using its outgoing tangent on a bend.
  For a tight reversal, turn in place first until the remaining angle
  can fit into the approach without a string of tiny forward steps.
* `TurnInPlace` interprets the destination as a direction. It turns by the
  shorter horizontal angle, choosing positive yaw for an exact half turn.
  Each group of four steps finishes over the original centre; within a
  step the body shifts weight onto the three supported tripods.
* `Combat` requires a separate live `Focus` actor in the same world.
  Set the navigation destination independently, for example to move
  sideways or back away. The planner aims at the focus from the predicted
  end of each stride. A focus displacement over 3 cm invalidates the
  preview without changing the landing already in flight. Losing the
  focus prevents the next cycle from starting. The forward iris tracks
  the target within its normal excursion (±19° yaw, ±11° pitch).
  `beholder.MeleeDemo 1` selects this mode for the arena approach and
  aims the eye at the mannequin's torso.
* `Fixed` clears the request. Existing routes start in this mode by default.

`GaitFacing.inl` rotates the proposed footprint about the **destination**
centre. It re-probes each site and fits all three claws with the new
wrist orientation. The current contacts stay in world space until lift.
The ground cycle solves support pressure, lean, joint timing and sweeps
with the rotation included. A cycle turns up to 20° while walking or
45° on the spot. The angle follows a quintic in elapsed cycle time.
The planner tries the ordinary foot order and opposite diagonals before
reducing yaw. On an open final approach it tries a stationary correction
instead of accepting a fraction of a turn with no distance left. The
moving gait can defer yaw where clearance or support is limited; a blocked
stationary turn must never start walking towards the bearing marker.
Wall exchanges, edge rolls and recovery retain their own orientation rules.

For isolated StrideParity PIE use `tools/native-staging/check_gait_stands.py`
with `cases=[19,20,21]` and review the JSON with `tools/review_gait_stands.py`.
For variants prepend `tools/native-staging/gait_facing_fixture.py` and define
`facing_case`: `mirror` (19–21), `short` (19), `api` or `blocked` (20),
`shift`, `rear` or `lost` (21). `blocked` and `lost` expect refusal with
all twelve tips loaded. The observer measures the actual globe's forward
vector separately from the body heading.

`yawF`, UE 5.9 isolated PIE, fixed 20 Hz, automatic gait ×3. Times
include deployment and are game seconds, not frame-rate measurements.

| Key | Movement | Final yaw | Limb transfers | Seconds |
| --- | --- | ---: | ---: | ---: |
| Y | Walk 320 cm towards −Y | −90° | 28 | 9.10 |
| U | Reverse over the same spot | 180° | 16 | 8.05 |
| I | Strafe 320 cm with the opponent at +280 cm X | 48.81° | 28 | 7.90 |

The body moved during all 72 observed flights, with zero measured slip
of continuously loaded tips. On U the largest horizontal departure was
2.65 cm and the body returned to its initial centre. On I the peak
horizontal errors were 1.71° for the body and 0.70° or less for the
globe. These errors describe the stationary, initially visible opponent.
After a sudden target shift or a start facing away, the body needs time
to catch up. Both cases reached the new bearing. A 120 cm route directly
behind the body split into 90° in place and 90° while walking. A blocked
pivot refused before the first lift; destroying the focus mid-stride
stopped the body after the current cycle, 148 cm into the strafe.

All three stands also reached their requested headings with Ctrl+1–5,
at fixed 3 and 90 Hz, mirrored and in a rendered run. In the arena the
body reached −4.26° for a −4.25° target bearing. Slot 7 hit `spine_03`
twice; a temporary obstruction caused withdrawal before any hit, and a
separate explicit halt held the pose. The 206 m T check reached X=13661.85
in 671.70 game seconds at fixed 20 Hz. Relative to `pullD`, the end
position, 1,563 beats, 1,595 transfers, 32 pairs and the sequence of
797 observed road swings after the join matched.

Installed `yawF`: main PIE **Y → U → I → Backspace** reproduced the
three headings and 28/16/28 transfers, with zero sampled slip. Backspace
returned to the arena spectator. The 22 isolated reports, six renders,
512 transition / six load checks and main observation are indexed in
`Saved/Yaw_6068b977072046eba00b4f85d06f17cc/summary.json`; see
`Facing.jpg` there for the paired views.

## One pull through two inside corners

Press **Ctrl+0**, then **3**. Watch the four contacts on the green wall.
They stay where they first landed as the shell rises and the free wrists
reach for the ceiling. On the way down, one ceiling foot goes directly
to the wall. That gives the pair which just folded a beat off before
it extends again. **T** uses the same planner in section 3.

`Follow` looks past the first change of normal to the next one. Both
turns must exceed `MaxStepAngle`. A nearly straight run has three phases:
change supports, pull on the four holds, change supports again. Each
exchange can advance by up to `TravelLimit`. The pull can use one or two
such advances without lifting a foot at their junction. The search is
bounded to eight same-face points. It rejects backtracking, a detour more
than 12 cm off the chord and a blocked shell sweep. Later waypoints remain
in the route.

`LinkFaces` tries a footprint centred halfway along the run, then at
3/8 and 5/8. `FindStance` probes the actual material and fits three
digits per site. It ranks socket assignments by their worst reach and
bend at the middle and both ends of the four-hold pull, and tests
balance at all three positions. The next exchange starts with those
same feet. The grid spacing no longer determines when to lift a foot.

On the initial approach from the floor the shell advances at most 5 cm
before both new grips seat. The exchanges and pull share a quintic curve
and a joint-limited clock. When a wrist leaves or returns to its socket,
its path blends between the moving shell and the world. Subdivision
follows both the change in blend weight and the time needed to turn the
wrist. Both wrists use the same subdivisions. Each trial rebuilds the
eight chains and checks forces, moments and sweeps on the fitted path.
A failed trial discards its poses and landing records. The ordinary single-corner
and short-step planners remain available. During execution the live
checks include future landings on the exit face, even during the first
reach. A lost landing can therefore stop the pull before leaving the floor.

In isolated PIE, prepend `gait_pull_fixture.py` to `check_gait_stands.py`
with `cases=[7]`, `rise` in cm and optional `wall_heading` in degrees.
`require_pull=True` checks the fixed-hold round trip in `review_gait_stands.py`.
`block_grip=True` puts a small obstruction in the first reach. In a
separate run, `lose_roof=True` removes ceiling collision during that reach;
the reviewer checks that the shell, wrists and four old tripods hold.
`regrips` counts transfers that start and end on the same plane.
`wallRiseCm` and `wallDescentCm` measure the longest uninterrupted vertical
travel on the same four wall tripods, including overlap with other feet.
`reverseCm` is half the excess vertical travel over the round trip.
`stalledSamples` counts successive heights differing by less than 0.00001 cm,
excluding the first and last 0.01 cm around the two endpoints.

### Measured pulls in UE 5.9 (`pullD`, 2026-12-23)

On **3** (80 cm, automatic gait, ×3), the round trip changed from
21 beats to 13. All eight wall regrips and the one ceiling regrip went
away. There were 11 paired beats and two singles, 24 limb transfers in
total. The shell moved during every beat. Each pair left four tripods
carrying load. At 20 Hz their smallest reaction was 0.178 body weights.
Peak sampled acceleration was 212.2 cm/s², below the 240 cm/s² limit.

| Fixed rate | Game seconds `duoF` → `pullD` | Repeated heights | Reverse travel (cm) |
| --- | ---: | ---: | ---: |
| 3 Hz | 37.00 → 19.67 | 2 → 0 | 16.38 → 0 |
| 20 Hz | 17.80 → 10.60 | 2 → 0 | 16.94 → 0 |
| 90 Hz | 17.41 → 10.26 | 162 → 0 | 17.01 → 0 |

Times include deployment and reversal. The repeated-height metric excludes
the wait at the ceiling for the return order. At 20 Hz the shell gained
32.44 cm on one set of four wall contacts, up from 5 cm. It covered the
same distance on four fixed wall contacts going down. Loaded tips showed
zero sampled slip. These rates are simulation settings, not rendered FPS.

At 20 Hz, **Ctrl+1** through **Ctrl+5** took 15.95, 12.70, 11.10, 10.45
and 10.15 s respectively. All five completed the same 13 beats. The
rendered automatic run took 10.65 s. Frames 04–06 in `Pull.png` show the
shell moving up between the same four grips as the free pair extends.

At fixed 20 Hz, raising the goal and ceiling changed the placement and
duration of the pull. Each of these round trips took 13 beats with no
regrips or measured reversals.

| Rise | Vertical travel on the same four wall grips, each way | Game seconds |
| ---: | ---: | ---: |
| 50 cm | 21.88 cm | 9.70 |
| 115 cm | 44.50 cm | 11.95 |
| 195 cm | 72.02 cm | 14.65 |
| 260 cm | 125.14 cm | 17.05 |

At 345 cm the route exceeded the lookahead and travel bounds. The
ordinary gait finished in 43.20 s with 36 wall regrips, 30.19 cm of
reverse travel and zero measured slip. The tested 260 cm rise is not
a universal limit: the available grip and clearance matter too.

On a side wall the first hooks changed from 5/7 to 3/7. With a 4 cm
protrusion on the front approach, 5 moved its landing 10 cm sideways.
Removing the future ceiling while 5/7 reached for the wall stopped both
wrists and the shell on the four floor tripods. Weak grip and a blocked
shell path were refused before a lift. Other checks included an automatic
8° approach, adjacent walls, 120 cm of ceiling travel, a 75° slope, a
rotating step with `MaxStepAngle=90`, stands 5–9 and 12–14, and the
512 arch transitions and six load cases.

On **T** the interval from 28.40 m to the return to the floor fell from
15.85 to 8.55 s. The 206 m checkpoint at X=13661.85 took 675.15 s
(previously 678.25), 1,563 beats, 1,595 limb transfers and 32 pairs.
All 797 observed leading-slot changes on the original road matched
`duoF`. The 3 Hz shortened finish at X=3060 took 972.33 s, 802 beats
and 834 limb transfers. Both runs used the same 13 corner beats as **3**
and measured zero slip.

After installation, **3 → Backspace** in the main editor returned to
the arena. The observer recorded 52 samples at about 3 Hz, 19.85 game
seconds including deployment, 80 cm up and 80 cm down. The four paired
attachments, four paired withdrawals, three paired replants and two
single transfers all moved the shell. The four remaining feet carried
nonzero reactions throughout each sampled pair. No slip was measured.
PIE stopped with no dirty packages.

Archive: `Saved/Pull_23bc6c6beba448809bde22df7df795d7/`. `comparison.json`
compares `duoF` and `pullD`; `motion.json` covers 230 completed pairs in
the isolated inside-turn checks. `evidence.zip` contains the traces,
rendered frames and drivers for the 28 isolated reports.

## Two feet at once in a six-foot stance

Press **Ctrl+0**, then **3** for the clearest example. On the first
floor-to-wall transition, watch the three pairs in order:

| Moving sockets | Action | Loaded feet before → during → after |
| --- | --- | --- |
| 5 and 7 | Reach together from their sockets and grip the wall | 4 → 4 → 6 |
| 4 and 6 | Lift together from the floor and land on the wall | 6 → 4 → 6 |
| 0 and 2 | Release together and retract to the shell | 6 → 4 → 4 |

**4** shows the handoff over the gap. On **8**, 5 and 7 reach around
the lip together before 0 and 2 retract. On **9** the order reverses:
0 and 2 push off and retract first. The near pair must carry the shell
alone until 5 and 7 catch. These numbers describe the test
orientation; the planner selects sockets from the measured surfaces.
On a simple four-foot step, lifting two would leave too few supports.

The two wrists have independent targets and orientations but share one
clock. The longer reach and the tighter joint limit govern both. A
subdivision for either wrist subdivides both paths. `SwingSlots` reports
both physical slots throughout the flight; the legacy `SurfaceContacts`
field reports just the leader. `ClawContacts` excludes both until the
common touchdown. Count a pair as **one beat and two limb transfers**.

The shell travels through the changes of support. An in-place change of
face uses a short push and pull along the two surface normals. At a fixed
reserve station the shell can compress by 2.5 cm and rise back to the same
centre. The planner checks the load and moment on the remaining tripods,
both wrist paths, shaft bends, peer clearance and the two landing patches.
A rejected trial discards its poses and landing guards before trying single
steps. Split tripods and a split starting bank on a pull-up favour sequential
grips. A body shift or new navigation order does not clear the last pair.
If both required sockets just folded, the planner tries either retained
foot across the corner first. A short placement along the old face is a
fallback when the direct transfer fails.

If a landing disappears in flight, the planner cannot credit the other
half as a completed pair. A lost **existing** hold is unloaded immediately;
continuing the transfer requires the remaining supports to balance the
shell through the next safe contact. The four-hold rule applies when
choosing the pair; a disturbance can leave three holds during recovery.

### Measured exchanges in UE 5.9 (`duoF`, 2026-12-23)

Isolated Play, fixed 20 Hz, ×3. Stand timings include deployment and
the return where applicable. T uses the same 206 m checkpoint as `parkH`.
Times are game seconds, not rendering benchmarks.

| Key | Route | `parkH` → `duoF` seconds | Beats before → after | Pairs | Limb transfers after |
| --- | --- | ---: | ---: | ---: | ---: |
| 3 | Wall and ceiling | 22.70 → 17.80 | 32 → 21 | 12 | 33 |
| 4 | Gap | 41.95 → 38.30 | 46 → 37 | 9 | 46 |
| 8 | Outside corner | 31.85 → 26.45 | 16 → 12 | 4 | 16 |
| 9 | Thin plate | 49.30 → 42.05 | 22 → 18 | 4 | 22 |
| T | Through X=13661.85 | 703.00 → 678.25 | 1603 → 1571 | 33 | 1604 |

The extra single placement on **3** and **T** is the retained ceiling
foot on reversal. On **T**, 14 pairs joined, 14 pairs withdrew and 5
pairs changed holds. The shortest measured shell path within a paired
flight was 1.64 cm. All 797 observed leading-slot changes on the road
from X=2660 matched `parkH`. The short finish at X=3060 at 3 Hz took
986.33 s, 810 beats, with the same 33 pairs. Measured slip between
consecutive loaded samples was zero on all five routes.

In `check_edges.py`, cases 28 and 29 remove the future grip under 7
mid-reach or deny it a piercing rating. The first stopped on the four
old holds; the second refused before moving. Case 30 forced a braced
pull-up, including two paired replants. Case 31 removed the floor
under 2 during the reach of 5/7. Feet 0/4/6 held until both hooks
landed, 0/2 withdrew in one beat and caught the top together on return.
On ordinary high steps all 24 transfers remained single.

The isolated stand and edge traces include 285 completed paired flights
that started on four remaining holds. In each flight both `HeadMount`s
moved at least 15.19 cm from their first sampled positions. The shortest
sampled shell path was 0.65 cm. These counts exclude T and interrupted
reaches. The runs include rendered Play, 3 and 90 Hz, Ctrl+1–5, adjacent
walls, a 75° slope and a 120 cm ceiling traverse.

To inspect a stand trace, run `python tools/review_gait_stands.py <trace.json>`
on a `check_gait_stands.py` recording. `beats` counts flights, `swings`
counts individual limbs and `sixFoot` lists the exchange kinds and slots.
For `check_edges.py` use `trace_motion=True` and `require_stroke=True`
at 20 Hz or above. The course recorder retains its original `swings`
field for beats; use `limbs` there for the individual transfers.

In the installed editor, **3 → 4 → 8 → 9 → Backspace** returned to the
arena after 88 beats (117 limb transfers). The shell moved in all 88.
The 29 pairs comprised 12 attachments, 12 withdrawals and 5 replants.
All four remaining tripods carried nonzero reactions throughout the
sampled paired flights. Measured slip was zero across 558 samples.

The first observer stopped on the single ceiling step used to reverse
direction. A piercing hook can stay seated with zero reaction: while 5
moved, the diagonal 1/7 carried the load and 3 stayed in place. The
corrected observer checked net force and moment, recorded three such
samples, and kept the four-loaded-foot check for every paired transfer.
The first editor process exited after PIE stopped. The completed run
used the same verified DLL in the reopened editor.

Archive: `Saved/Duo_44ffe1fb994c4226987502e6fc50305f/`. `summary.json`
identifies both editor recordings. `Duo.png` shows the paired reaches
and releases; `comparison.json`, `motion.json` and `evidence.zip` contain
the timing comparison, flight measurements and isolated traces.

## Dynamic recovery — stands 15–18

In Play, enter `beholder.Stand 15` in the console (substitute 16, 17
or 18). **C** toggles the camera and **Backspace** returns to the arena.
These stands use disposable actors on the demo level. The stand changes
collision or applies an impulse; it does not schedule a rescue in the gait.

| Stand | Disturbance | What to watch |
| --- | --- | --- |
| **Z** / 15 | A tile under 2 disappears during the swing of 0 | 4 and 6 stay fixed, 0 lands early, 2 reaches the lower deck |
| **X** / 16 | The rear bank drops out from under 0 and 2 | Both feet reach down together and brake the pitch |
| **V** / 17 | All four supports disappear over a 32 cm drop | No loaded claws in flight, extension before landing, compression and rise |
| **B** / 18 | A lateral +45 cm/s impulse during a step | Side drift, braking and steering back to the original goal |

`GaitArrest.inl` starts from the last published shell and wrist poses.
It estimates incoming velocity from consecutive timed poses, adds an
external impulse once, and projects the centre onto the surviving support
edge. During the catch the remaining feet bear only part of the weight.
The resulting acceleration and moment drive translation and tilt; in free
flight the centre follows a parabola. This is a reduced model with a
75 cm radius of gyration, small rotation vectors and 980 cm/s² gravity.
Time to contact is independent of the gait speed multiplier.

The preflight checks the load, shaft and claw sweeps, joint rates, bend
and reach before replacing the route. A free wrist has no reaction until
touchdown. `DriveAcceleration` is in cm/s², `ClawContacts` in body weights.
Their resultant is up + acceleration/980. During tipping the moment about
the shell is **not** zero. The static solver still requires at least three
contacts; a transient pair instead has to reproduce the predicted moment.
At contact a finite braking stroke removes the incoming linear and angular
velocity, followed by a smooth rise and ordinary navigation.

The catch starts on open, approximately level ground. With two surviving
feet and no local landing under one or both lost wrists, the other sockets
can reach a rated overhead or lateral grip while the shell tips. The
three-claw patch and its backing must be present at every live check; a
hook is limited to 80% of its rating. The normal Z/X stands include a
ceiling but the lower deck is reachable, so no upper feet are needed.
`tools/native-staging/gait_arrest_fixture.py` can remove the backup deck,
weaken the anchors, substitute walls, or trigger a second collapse.

The moving four-foot fall searches for a common horizontal landing
3–80 cm below nominal ground height. The admissible region is further
limited by the 39 cm compression budget, strength, joint rates, available
reach, shell clearance and a 0.34 rad tilt envelope. It does not model
unbounded falls, tumbling or ragdoll impacts. Without a verified catch
the command stops and invalid contacts lose their reactions.

### Verified in UE 5.9 (`arrestE`, 2026-12-23)

Main Play ran **Z → X → V → B → Backspace**. All four reached X=3240
on twelve lower tips. The observer recorded 329 samples after the
disturbances, with 0 cm measured slip across consecutive loaded samples.
Z went 9 → 6 → 12 tips, X went 12 → 6 → 12. V went 12 → 0 → 12,
contacted at Z=2575.99, compressed to 2558.65 and recovered to 2568.
B reached 11.74 cm off the centreline and finished back at Y=−4200.
The spectator returned to the arena. PIE was stopped, dirty packages empty.

Isolated Play passed all four at fixed 3 Hz ×1, rendered 20 Hz ×3 and
90 Hz ×5. At 20 Hz the Z/X peak tilts were 12.29°/11.52°, with a
peak resultant vertical reaction of about 1.23 body weights. V peaked
at 2.38. With the lower deck removed, the first upper contacts were
3 on Z and 1/3 on X, both with a ceiling and with side walls only.
Both weak-grip variants stopped without crediting the failed supports.
The mid-swing drop and the two-stage drop also finished on twelve tips.
For the latter, a first fixture left the target 32 cm above the new
walking height: the body landed and reached the target XY but navigation
returned −4. The corrected fixture places the goal above the lower deck
before movement, as on V.

The 23 isolated reports include stands 5–9, tile variants, mixed and
collapsing supports, roll, melee, edge cases 12–26 and the shortened
T course at 20/3 Hz (842 swings each). The separate arch/load check
passed 512 transitions and six load cases. Receipts, rendered frames,
source and previous DLL: `Saved/Arrest_1df4708b54d64943a2dd3ce9417016c9/`.

## Reactive tile loss — 9 and T, part 5

Press **5** in Play to isolate the yellow plate. **Backspace** returns
to the arena. The stand removes collision and drops the plate under a
loaded foot. Neither the stand nor this part of T requests overhead
assistance. The gait sees the lost contact on its next live support check.

* The four ground feet are 0/2/4/6. When one loses its support, the
  other three must balance the incoming load and the stationary shell
  without that foot. The shell is kinematic: it holds its measured centre
  during the reach rather than simulating a free fall or an impact.
* The displaced foot gets the first attempt, even if it just landed.
  Search directly below, then along the two tangent axes out to 80 cm,
  probing down 24 cm. Require all three digits, chain and joint limits,
  load balance and swept clearance. A successful landing replaces the
  old forecast. Stand 9 has a deck 10 cm below; on T a full tripod can
  fit on the solid edge ahead instead. To leave the depression the next
  stride tries to bring all four feet forward onto the walking plane,
  avoiding lifts back onto the same patch.
* If no local landing passes, try a folded upper socket against measured
  overhead or side material. The three feet must hold during extension.
  The hook needs a rated capacity of at least 0.035 body weights after
  the 20% reserve and must pass the actual load solve. Only then can
  it bear load while the displaced foot retracts. The mixed-support
  planner chooses the next contacts and releases the hooks on exit.
* If a stationary hold fails, the dynamic catch above gets a chance
  before stopping. The older double-loss stress fixture explicitly
  requests reserve in advance; the new stands do not.

### Verified in UE 5.9 (`reflexG`, 2026-12-23)

In the main editor, **9** finished in 18.22 game seconds. Across 47
samples the upper four legs stayed folded. At the drop the loaded tip
count went 12 → 9 → 12. Slots 2/4/6 held the shell while 0 reached the
lower deck. Measured shell displacement during recovery and slip of
planted tips were both 0 cm. **Backspace** restored the arena spectator.

In isolated PIE at fixed 20 Hz and ×3, stand 9 took 5.40 game seconds
and 10 swings, including the forced retry. The same approach worked
without a ceiling and at 3 Hz ×1 and 90 Hz ×5. Removing just the lower
deck moved the landing 36 cm forward. Widening the opening past reach
instead brought slot 1 onto the ceiling 0.45 game seconds after the
drop; the upper feet together peaked at 66.6% of body weight. With this
wider opening and either no roof or `BeholderPierce=0.001`, motion
stopped without deploying an upper leg.

Shortened T (100 m, ×3) reached X=3060 at both 20 and 3 Hz, with 842
swings and no sampled slip. Slot 0 caught the edge 24 cm forward.
Both runs also crossed the 6.1 m gap, turned over the block and sheet,
and traversed the high steps. Recordings, screenshot and build hashes:
`Saved/Reflex_39c489f2eb82474b9210241979affcf3/`.

## Movement speed on obstacles

`Beholder_Gait_Demo → Details → Gait → Movement Speed Multiplier`
requests a rate from **1 to 5** (default **3**, experimental **5**).
The planner clamps the request to this range. The spawned stands copy
the placed body's setting. **NumPad 1, 2, 3, 5** override it in Play;
**NumPad 0** restores the body setting. Without a numeric keypad, use
`beholder.MovementSpeedMultiplier 2` in the console (0 clears the override).
The override is shared across stands and lasts for the editor session.
The HUD shows the requested multiplier and measured speed in cm/s.

Use **Ctrl+0–5** for the [speed presets](#play-controls). T defaults to 4 and retains
the selection across navigation requests. Auto and 4 allow the full
multiplier. Modes 1–3 use a fraction of the requested increase above
1×, according to the selected cruise speed (30, 100 or 200 over 350).
This also affects a climb when the local planner chooses cautious
footwork. A rate change takes effect on the next planned window;
a committed crossing can span several steps.
Game time, gate motion, ballistic falls, strikes and the driven roll on
**R** run on their own clocks.

On open ground the request enters the speed envelope before braking and
corner limits. On a clear straight the planner can try a longer stride
up to `TravelLimit` (at most 80 cm). On uneven terrain link and wrist
rotation bound each interval separately. The planner tests the resulting
acceleration and contact forces before accepting a faster interval.
During a grip exchange a free wrist can slow near a fold. When the body
moves with it, forward and backward passes reserve time to accelerate
and brake. If the resulting loads fail, the planner tries a uniform
period for the transfer instead. At low frame rates the rig
still sees the curled foot, reopened claw and touchdown in order.

### Carrying speed over low steps (riserC)

Press **Ctrl+0**, then **2** for the three 4 cm treads. On a clear
straight the planner first tries to lift and advance the foot together.
It sweeps the lid and claws along that arc before accepting it. If a toe
would catch the edge at touchdown, the planner tries backing the landing
pattern up in 4 cm increments before taking a much shorter stride.
The usual low-step limits (6 cm height change, available lift, joint
rates, balance and full collision preflight) still apply.

If the arc fails, the foot can still rise vertically, cross and descend.
Auto uses cautious pace for that fallback. Turns, moving traffic, low
ceilings, explicit braking and **Ctrl+1** keep the conservative stroke.
High steps (**0**) use the [edge transfer planner](#edge-transfers).

Isolated UE 5.9 PIE at the default 3× rate, game seconds. The crossing
window measures the body from X=3110 to X=3780, including the leading
and trailing feet. Total time also includes deployment and stopping.

| Stand 2 | Crossing, keysC → riserC | Total, keysC → riserC |
| --- | ---: | ---: |
| Auto, fixed 20 Hz | 14.65 → 10.00 | 19.60 → 14.60 |
| Pursuit, fixed 20 Hz | 15.60 → 11.20 | 20.10 → 15.55 |
| Auto, fixed 90 Hz | 14.34 → 8.09 | 18.08 → 11.30 |

All six runs loaded all three treads, with zero sampled slip. Auto
stayed in fast gait during the crossing at both rates. Moving the treads
by −9, +12 and +3 cm and changing their heights to 5, 6 and 3.5 cm in
PIE exercised both fast and cautious gait (14.90 s total at 20 Hz).
`tools/review_gait_stands.py` reports `crossingSeconds` and, for traces
with active pace recorded, `crossingModes` during swings.

The installed module also completed **2** in the main editor (76 swings,
all three treads, fast gait throughout the crossing, zero sampled slip,
12 loaded tips at the finish). This variable-rate run took 38.94 game
seconds including setup, 23.62 s in the crossing window. Compare speeds
only at matched frame rates. Stand **7** with a temporary shortened finish
completed at fixed 20 and 3 Hz, including the transition to the wall.
Reports: `Saved/Riser_9c7c2f5bc59c4566ac66f5cd9ffbad4e/summary.json`
and `comparison.json`.

### Comparing rates

Use separate `StrideParity` copies with the same map, physics settings
and fixed frame rate. For `tools/native-staging/check_walk_course.py`,
set `tag` to a unique report name, `end_x=13660` and `multiplier` to
1, 2, 3 or 5. Omit `multiplier` for a pre-feature baseline. The observer
times the measured **T** run after the cancellation check through the first sample at or beyond
X=13660, including deployment, planning waits, gate motion and recovery.
The restart and arena return are verified separately. `times` contains
first crossings in game seconds; numeric keys are forward centimetres
from the start, not world X. `heldFrames` counts repeated non-swing
cursors, not a CPU profile. Compare the same 206 m interval at fixed
frequency: the minimum visible poses per step make a 3 Hz editor run
a different workload. The green finish marker is much farther away.

### Movement timing (tempoE, UE 5.9)

Isolated PIE, fixed 20 Hz. Each stand starts from deployment. Times are
game seconds; the multiplier is a request, not a guarantee of speedup.

| Stand | Before (tumbleC) | Default (3×) | Primary swings, both runs |
| --- | ---: | ---: | ---: |
| 5 · 20 m straight | 26.95 | 25.45 | 156 |
| 6 · Steps | 28.40 | 19.55 | 76 |
| 7 · Wall, ceiling and return | 78.75 | 44.00 | 56 |
| 8 · 6.1 m gap | 64.65 | 42.05 | 46 |
| 9 · Tile loss and recovery | 24.80 | 12.50 | 21 |

At 20 Hz, 156 separate swings need at least 23.4 s for three
published poses each. The straight is already close to that limit.
The larger savings come from timing each part of the swing rather
than making the whole limb move at the rate of its slowest joint.
All five default runs ended upright on twelve lower tips. Measured
loaded-tip slip was zero; the largest sampled difference between
the animated claw and the reported contact was 0.0022 cm.

On **T**, start to road entry (96 m along X) took 394.65 s instead
of 610.30 s. At 206 m the default request took 778.85 s instead of
1,067.30 s (27.0% less time, 1.37× average forward speed). The count
fell from 1,717 to 1,674 primary swings. The run included all 17
events, with the lower legs folded for 440 cm across the gap.

| T interval, seconds | tumbleC | 1× | 2× | 3× | 5× |
| --- | ---: | ---: | ---: | ---: | ---: |
| Initial straight | 27.05 | 27.00 | 25.85 | 25.55 | 25.20 |
| Steps | 25.30 | 18.50 | 18.50 | 18.50 | 18.50 |
| Wall and ceiling | 75.10 | 74.40 | 52.35 | 42.50 | 40.60 |
| Gap | 61.10 | 55.75 | 42.45 | 41.00 | 40.75 |
| Tile and recovery | 60.90 | 54.85 | 39.75 | 35.95 | 34.00 |
| Thick block round trip | 101.75 | 100.75 | 62.05 | 57.35 | 54.50 |
| Thin plate round trip | 79.30 | 78.55 | 53.25 | 49.50 | 46.90 |
| Pull-ups and descent | 105.90 | 104.45 | 68.75 | 60.35 | 54.95 |
| Connecting stretches | 73.90 | 70.85 | 64.60 | 63.95 | 63.60 |
| Original obstacle road, first 110 m | 457.00 | 454.80 | 380.55 | 384.20 | 381.10 |
| **Total** | **1067.30** | **1039.90** | **808.10** | **778.85** | **760.10** |

These are single runs. Pace 4 persisted throughout all four tempoE
runs; tumbleC switched to Auto after the straight. This accounts for
part of the change even at 1×. The steps hit their cadence limit in
pace 4. On the obstacle road, increasing the multiplier beyond 2×
gave no consistent improvement. Across the four runs the largest
sampled force residual was below 0.000001 body weights and no planted
tip moved between consecutive samples.

With a fixed 3× request, tapping **1**, **2**, **3** or **4** at
the start of navigation on stand 8 gave 47.05, 44.50, 42.90 and
42.10 s respectively. All four runs used 46 transfers and carried
the folded lower legs from X=3160 to X=3600. On stand 6, selecting
pace 1 versus 4 at the same 3× request took 69.70 versus 20.00 s
(116 versus 72 transfers). One step candidate was refused in pace 1;
both runs reached X=3840 without sampled backward motion or slip.

At fixed 3 Hz, the
shortened 100 m T run reached X=3060 in 1,118 s and stopped on twelve
tips. Cases 12–26 covered the clockwise turn, a rotated starting
stance, the inclusive 90° threshold, lost grips and blocked landings.
Rendered 12–14 passed. The F round trip took 30.30 s, including a
clockwise half-turn with 4/6 on the floor and 5/7 on the wall.
The largest sampled displacement of a held claw bone during that turn
was below 0.000004 cm.

The 5× runs also passed stands 5–9, the 90° rotating step, a short
ground-only crossing, mixed wall/ceiling supports and a collapsing
bank. The separate roll and melee approach checks passed with the
default setting. The first pace fixture tried to write a read-only
instance property; the reported runs instead used game input and
checked the navigator's selected pace.

After installation in `Lvl_ThirdPerson`, **T** loaded all 33 actors.
NumPad 1/2/3/5/0 changed the override and restored the 3× body default.
The navigator reported 4 → Auto → 1 → 2 → 3 → 4. **C** switched
camera twice. **F** completed in 34.25 game seconds, with hooks 5/7
loaded 70 cm before the lip, 204 mid-turn observations, no measured
slip on either pair, then twelve tips back on the floor. **Backspace**
returned to the arena spectator. PIE ended with no dirty packages.
The archive `Saved/Tempo_718c975151a846d7bae425162449dc77/` contains
`summary.json`, the main and isolated reports, `Turn.png` and the
previous DLL and Blueprint.

## Shared stride on a supporting face

`FPlan::Cruise` chooses a stride length and probes the next four tripods
in the current support plane. The frame follows `FSample::Up()`, which can
differ from both world vertical and shell +Z after a change of sockets.
Only the tangential part of travel moves the desired footprint. The
normal part changes the distance from the body to the material. `StrideOrder`
orders actual loaded sockets by side and distance along the route. This
also works when the front of the shell is the supporting side.

On a level bank the pressure-polygon solver can run the telescoping wave.
With hooked supports the planner tries to keep one row fixed, up to
48 cm of deferred travel. That distance goes into the next probe, never
into a translation of a loaded foot. `WalkTransfers` checks alternative
lift orders over the whole cycle, as it does with mixed supports. During
each reach the body advances and can sag under gravity. Force and moment
balance use the world load `+Z + acceleration / 980`; a wall normal does
not become gravity. Pressure, friction, grip strength, shaft limits,
lid clearance and all three digits still constrain the accepted steps.

Forecasts use the planned touchdown and held contacts, stop at a change
of face, and are discarded on a change of command, pace, rate, traffic or
support. When a translated footprint does not fit, the planner can shorten
the step or refit the receiving lanes. Corners, rough terrain, mixed banks
and outside-edge rotations have additional geometry and transfer rules.

### Shared stride measurements (`uniteE`)

Isolated UE 5.9 Play, fixed 20 Hz. Times are game seconds for the full
round trip or to the indicated course checkpoint. Both builds used
the same speed request within each row.

| Route | Previous time → new | Foot swings |
|---|---:|---:|
| 7, wall → ceiling → floor, ×3 | 44.00 → 22.80 | 56 → 32 |
| 7 with 120 cm ceiling excursion, ×3 | 83.20 → 33.65 | 92 → 42 |
| T, shortened 100 m finish, ×5 | 378.65 → 357.70 | 899 → 875 |
| T, 206 m checkpoint, ×3 | 778.85 → 749.20 | 1674 → 1640 |

The first three comparisons use `sheetD`. The 206 m reference is
`tempoE`, which also predates the new thin-plate transfer. Its wall
section alone (28.4 m mark to floor return) took 42.50 s vs 21.05 s.
On the extended 7, the shell moved more than 1 cm during all eight
wall and ten ceiling swings on three tripods, compared with none
before. Sampled planted-tip slip was zero. The 75° panel fixture
approached on the ground, then returned 80 cm across the panel.

Installed editor Play: T → C → C → 7 → Backspace. Stand 7 took
44.24 game seconds at the editor's variable cadence (142 observations),
with 32 swings and zero sampled slip. It returned to 12 floor tips,
then unloaded to `SpectatorPawn`. See `comparison.json` and `summary.json`
in `Saved/Unite_66fb0309c1b24810bb832e1bd942f235/`.

## Inside corners: Max Step Angle

Select **Beholder_Gait_Demo → Details → Gait → Max Step Angle**
(`BP_BeholderEight.MaxStepAngle`, default **70°**) before Play. The
temporary body copies the placed instance's setting when the stand
starts. Press **3** for the round trip or **T** for section 3 of the
continuous course. Changes to a running body apply to its next plan.

The angle is the turn between the current and requested support
normals: flat is 0°, a square corner is 90°, and an interior angle of
110° gives a turn of 70°. The planner limits the setting to 0–90°.
Through the threshold, including equality, it steps with the current
feet. Above it, the HUD shows `Смена опор` and the body keeps its
heading and attitude. Set 90° to watch the previous rotating step on
the same wall. A switch does not bypass the material or clearance
checks. A convex corner uses the same angle threshold but rotates
the shell during the exchange; see [Edge transfers](#edge-transfers).

`GaitFaceStride.inl` chooses four landing sites in a tangent frame.
For each site it considers all eight sockets and their actual reach,
including the receiving face's distance, departure angle and remaining
extension. It assigns four distinct sockets together. Usually the new pair
takes load before retained feet change faces. On reversal a retained
foot can cross first if the other three supports balance. If the next waypoint continues
along the wall, the first pull starts with the old feet still planted.
The unneeded legs close and retract to their own sockets. The next
command uses the support normal independently of the shell's +Z.
Every planned pose passes the existing balance, chain and sweep checks;
an unsafe selected combination can stop the transfer. The assignment
does not enumerate all possible collision-free trajectories.

On the unmodified stand the loaded sets are **0/2/4/6** on the floor,
**4/5/6/7** on the wall and **1/3/5/7** on the ceiling. Six legs share
load during the exchange. Those numbers describe this orientation,
not fixed wall and ceiling groups. The return reinstates the floor
stance for the rest of the course.

## Walking course (UE 5.9)

Start Play in `Lvl_ThirdPerson` and press **T** in the game viewport
(`beholder.Stand 11`). Press **T** again to restart, **C** to switch
between tracking and free flight, **Ctrl+1–5** for speed, **Ctrl+0** for automatic
pace, and **Backspace** (`beholder.Stand 0`) to return to the arena.
The same body, eight limb chains, navigator and tracking camera stay on the
course from deployment to the finish. **R** switches to rolling. **1–5**
are still available as individual tests. **8 / F**, **9 / G** and **0**
isolate the outside corner, thin plate and pull-up respectively
(`beholder.Stand 12`, `13`, `14`).
Each includes the return journey.

| HUD | Section | What to watch |
| --- | --- | --- |
| 1/13 | Speed | 20 m straight, starting in pace 4. |
| 2/13 | Steps | Three 4 cm rises along the next 8.4 m. |
| 3/13 | Wall and ceiling | Change supports, climb, hang from the ceiling and return to the floor. The wall and ceiling then lift clear of the path. |
| 4/13 | Gap | Cross a 6.1 m break. In the middle only ceiling grips carry the body. |
| 5/13 | Lost support | A loaded rear tile drops during four-foot support. The displaced foot finds the lower deck or the solid edge. |
| 6/13 | Верхнее ребро | [Выход на бок блока](#поворот-на-толстом-блоке). |
| 7/13 | Нижнее ребро | Спуск вдоль грани высотой 310 см и выход под блок. |
| 8/13 | Return | Climb back over both convex edges. |
| 9/13 | Thin plate | Roll 360° onto the underside of the 24 cm sheet and reverse, with no end-cap contacts. |
| 10/13 | Pull-up | Shift forward, bring the rear feet in and step up 105 cm. |
| 11/13 | Second pull-up | Plan a new crossing for the next 75 cm rise. |
| 12/13 | Descent | Step down 75 cm, then 105 cm, without bracing on either riser. |
| 13/13 | Полоса препятствий | [Дорожные точки и финиш](BeholderDynamics.md#очередь-желаний-на-трассе-t). |

`GaitStands.cpp` builds the approach at runtime. Each intermediate
destination is issued after successful arrival with a valid stance.
There is no new deployment between legs of the trip. The approach joins
the road at its actual collision edge; the gap has no hidden floor. The
tracking camera moves to the side for the climb and overhead grips,
then swings around the back to look past the wall on the road.

Edit `/Game/BeholderPrototype/Stands/Lvl_BeholderWalk` for the long road.
It is a geometry sublevel, loaded only on demand. The `WalkingCourse`
folder contains 33 actors: 27 surfaces used by the feet, four obstacles
that change the gait, the road entry marker and the green finish. The surfaces
include the original 20 km road, three cylinders and 13 spheres.
`Beholder_Walk_Start` is the TargetPoint at (2660, 180, 1414.998) cm in the
sublevel. **T** streams it at a Y offset of +8192 cm to clear the arena.
The body starts 96 m before the marker at (−6940, 8372, 1414.998).
Keep exactly one actor tagged `BeholderWalkStart` on the flat approach
and one tagged `BeholderWalkFinish`. The latter is the final target.

The four obstacles without foot contact are `BP_ObjectToSearch8` (shorter
steps), `BP_ObjectToSearch6` (crouch), `bp+Pawn5` (step over) and
`bp+Pawn6` (detour). The detached slab `BP_ObjectToSearch9`, the opposite
wall `BP_ObjectToSearch7` and six unused spheres (`Sphere`, `Sphere5`,
`Sphere6`, `Sphere9`, `Sphere12`, `Sphere14`) were removed. The remaining
actors retain their original labels.

The stand waits for level visibility before deploying a separate body.
Both `Beholder_Navigator.Goal` and the arena controller's `DemoDestination`
point to `CombatDummy_Manny`. The temporary
camera, lights, body and navigator are destroyed on exit, and the level
instance is unloaded. The map is in `AlwaysCookMaps` because it is
referenced by package name rather than linked into the persistent level.

Under a low ceiling the descending sockets can compress a **planted**
shaft even when the airborne foot clears the ground. `Cycle` now checks
the tapered sections of all four lower legs while crouching, before
selecting a wave, an arch or a shorter step. The same live collision
checks still apply to the chosen motion.

On the descent from scattered supports a planted eye can come close to
its socket. If the nominal fold intersects itself, `FitFolds` tries a
different bow amplitude for the affected leg over the compressed part
of its path. The socket, eye and foothold stay fixed for each pose.
Each candidate must clear the tapered shafts of that leg throughout
the interval, including the transitions into and out of it. The planner
then recalculates timing and checks the route against the world and
other legs.

### Edge transfers

`GaitEdges.inl` extends `FPlan`. `BeholderEdge` on a body-centre waypoint
requires a transfer and uses the goal's +Z as the receiving normal. The
same planner is available to nearby `BeholderSurface` and
`BeholderAutoSurface` orders and local raised or lowered destinations.
For example, place the shell 155 cm back from the lip and 105 cm above
the floor. For a 105 cm high step put the goal 310 cm forward and 105 cm
up from the shell. For a 90° outside turn it goes 260 cm forward and
260 cm down, +Z pointing out of the wall. On a 24 cm sheet put it 234 cm
directly below the shell with +Z pointing down. Give the solid collision
components `BeholderPierce=3` to permit loaded hooks, including ones
on the upper face. Use `BeholderPierce=12` for the reinforced sheet on
**9** and **T**. The stand numbers select geometry, not limb paths.

**One continuous transfer.** Try **Ctrl+0**, then **0** for the high
step, **8** for the wall or **9** for the thin plate. Each stand issues
one outbound edge order and one return edge order. **9** inserts two
ordinary ceiling walks between them. The shell starts and ends each
order at rest. Within the order it keeps moving while the legs change
support. On T, successive destinations are still separate orders with
a checked stance between them. Auto requests the normal gait for a thin
plate and fast gait for the wall and high steps. A [speed preset](#play-controls)
changes the requested timing of the next transfer; reach, joint rates
and available grip still limit the actual speed.

`CarryThrough` uses the measured lip, approach direction and face
normals. The contact planner first chooses the tripods, swing order and
free wrist paths. The shell then follows a single time curve through
guides tied to those events. Neighbouring quintic spans share velocity
and acceleration at the join. Rotation about the edge is unwrapped;
intermediate quarter-turns are guides rather than stops. The motion is
procedural, with a translational load solve, not a free fall.

On every fit the planner rebuilds the shafts from the moving sockets to
fixed world contacts, checks extension and measures joint turns. The
planner subdivides fast wrist arcs while preserving mid-swing, opening
and landing events. A free wrist can take more time locally. When all
the feet are locked, the shell drives joint rotation, so a tight bend
can lengthen the whole span. The planner refits against the new times
and checks inertial loads across the joins. Before fitting the legs it
merges root translations below `SceneComponent`'s move tolerance, using
the exact destination on approach. World sweeps, peer clearance,
claw and bend checks run on the final poses before the body moves.

#### Поворот на толстом блоке

**8 / F** — со стартовой площадки на бок блока и обратно. **C** переключает
боковую камеру на свободный полёт. На **T** в точке 53 м Бехолдер обходит
оба ребра и возвращается тем же путём.

В [повторе с трассы `T`](../to_work/onePush/Replay.html) выберите
«Вниз 1» → «Прежний спуск 1» → «Убраны». Пунктиром показано, где
в это время в прошлой версии были шар и задняя лапа. Нажатие на
график под повтором выбирает ближайшие по времени кадры обеих записей.

На любом спуске нажмите «90°», чтобы увидеть две синие опоры.
Флажок «Захват – гнездо – центр» показывает выравнивание при вращении.
Кнопка «≈165°» позволяет сравнить изгиб синих и фиолетовых лап сразу
после подхвата. «По кругу» повторяет один спуск от толчка до доворота.
Стрелки ← и → переключают кадры, пробел запускает и останавливает просмотр.

[Правило поворота](../movmetnt.md#переворот-через-ребро-толстого-блока)
относится к внешнему прямому углу. На **9 / G** используется отдельный
манёвр вокруг тонкой плиты.

`GaitEdges.inl` определяет ребро по пересечению измеренных плоскостей.
Если для перехода нужна смена лап, `TurnOver` поворачивает корпус на
угол между нормалями плюс 90°. При стандартном пороге 70° на стенде
`8` следить за тремя парами: 0/2 завершают толчок, 4/6 одни удерживают
верхнюю грань до [подхвата парой 5/7](BeholderDynamics.md#стенд-8-в-onepush).
После переворота на 180°
лапы 4/6 по одной переходят на стенку к 5/7. При повороте стенда
или смене направления номера лап в этих ролях могут отличаться.
При пороге 90° доступен обычный шаг с поворотом на ходовой четвёрке.

При запросе сразу противоположной стороны толстого блока `CrossEdge`
проверяет оба переворота через промежуточную стойку. На `T` эта стойка сама
служит целью. [Проверки обоих режимов](MovementChecks.md#внешние-прямые-углы-блока).
[Проверка переворота в `tumbleC`](#clockwise-half-turn-verification-tumblec-ue-59).

#### Подтягивание на уступ

For a pull-up the
ray hit on the vertical riser only locates the lip. All actual tripods
are on one of the two horizontal faces.

**0 / High steps** (`beholder.Stand 14`, or T sections 10–12) try the four
walking feet first in each direction. The shell lowers into the push,
pitches up and reaches the upper bank during the lift. It passes over the
lip as the rear feet follow. On descent it reaches down from the high
bank, sinks below walking height and rises on the last two placements.
Each foot moves separately; the other three must balance the shell.
A foot can pull only if it has established a grip on suitable material.
If reach, load or clearance checks fail before motion, the planner
discards speculative landings and tries the older sequence of separate
transfers. It can then try two upper grips if needed. Every candidate
must pass preflight. There is no mid-swing switch to the other route.

On `treadB` the T interval from 68.0 m to 80.4 m took 49.55 s and
48 swings versus 60.70 s and 64 swings in `uniteE` (20 Hz, ×3).
The shortened course crossed all four changes of height using only
0/2/4/6 at both 20 and 3 Hz. Rendered stand 14 took 26.90 s; the
installed editor took 43.67 s at variable cadence with no sampled
slip. Cases 20/22/24 used 5/7 on the obstructed ascent and no upper
feet on descent. Case 21 refused both routes before moving. Two earlier
fixture runs failed to locate the studio marker before the first trial;
`stair26` used the corrected position. Receipts and `stride.png`:
`Saved/Tread_8f2d63371ba84e32842e068f1a7cef17/`.

**9 / G** (`beholder.Stand 13`) shows the thin plate from the same side
as **F**. The two broad faces must belong to the same component and
share a reachable free edge. The rim guides the wrists but never
supports a foot. `RoundSheet` rolls the shell **360° clockwise** in
the stand's side view. It gets the direction of the roll from the
starting surface normal crossed with the outward edge direction.
The centre follows a semicircle past the rim. On a reinforced sheet the
shell coasts through the handoff at 250°. A deep block still uses two
individual corner transfers.

| +X stand | Above | Below | Action |
|---|---|---|---|
| 0° | 0/2/4/6 | — | Compress, then extend the rear legs and start turning on the approach. |
| 44–92° | 4/6 | — | Release 0/2 together and fold them while the shell turns to face down. |
| 180° | 4/6 | — | Reach with 5/7 as the centre crosses the sheet's mid-plane. |
| 246–254° | 4/6 | 5/7 | Seat 5/7 below and transfer load with all twelve tips fixed. |
| 270° | — | 5/7 | Face up as 4/6 withdraw together around the rim. |
| 300° | — | 5/7 | Extend 1/3 to the deeper grips. |
| 342–360° | — | 1/3/5/7 | Brake on four feet, finish facing +X and walk left (−X). |

The circle lies in the plane of the measured surface normal and edge
direction. Its centre is set back from the middle of the lip. Its radius
depends on shell size, sheet thickness and available reach.
During push-off the body rises from the crouch onto the entry
tangent. The roll starts before the rear feet lift. The centre follows
that tangent during the two-foot phase, then the arc and the far
tangent before returning to walking height.

This is a planned motion with an inverse load check. The push ramps up
angular speed, then the shell coasts at that speed until the braking
pair lands. The fitted interval depends on the joint limits of both pairs.
The moment required about the shell centre is `0.4 R² α / 980` in body
weights times cm, using the angular acceleration of consecutive fitted
poses. `DriveMoment` and `DriveAcceleration` expose the demands. When
only one pair is loaded, `RimLoads` solves at the six individual
claw points: two wrist centres alone cannot supply a couple around the
line joining them. Each tip gets one third of its foot's grip budget.
`ClawContacts` reports those nonuniform forces. An infeasible stroke
is rejected before lift. This exception does not enable two-foot
walking or rely on the emergency fall-arrest mode.

The angle and distance along the arc use the same clock, but the shell
does not have to point along the tangent. `Glide` integrates cubic speed
ramps and a constant-speed interval. `VaultDistance` matches centre
velocity on both sides of each angular guide. `CarryThrough` refits the clock
after joint timing changes. Only free wrists follow the turning sockets;
the last section aligns with its socket before the final fold so a frame
that includes the entire tuck can retain that orientation.

The first two hooks stay fixed from the handoff to arrival. The second row
arches laterally around those hooks. The shell ends upright, but
`SupportNormal` points down: subsequent strides follow the ceiling.
Stand 13 walks 120 cm left and back to the original approach line.
On the reverse roll 1/3 push away from the underside and fold while
5/7 hold below. Then 4/6 catch the top and 0/2 join
them for braking. The final floor stance is 0/2/4/6.

The two rows fold and reopen at different angles. `Release` first aligns the
planted wrist with that future socket, then transports the orientation
back to the current socket. Extending the leg reverses the bend. This
preserves the tripod's heading on the floor without turning a loaded
wrist. Aligning to the current socket alone left the two rows twisted
by +90° and −90° after the round trip in `orbitD`. The first clearance
refusal then came much later, at the narrow passage on the road.

On **T** the plate ends in +Y. The planner selects the rows by their
socket positions: 0/4 push off, 2/6 hold above, 3/7 catch underneath,
then 1/5 join them. The next order goes straight back around the edge:
1/5 push off, 3/7 hold below, 2/6 hook above, then 0/4 join them.

The entire transfer is checked before the first lift. During execution
the plan guards loaded tripods and outstanding landings, retiring a
landing from the lookahead when it becomes a live hold. A broken hold
immediately stops contributing force. The remaining feet can carry the
body to the lost leg's next swing only if every intervening pose passes
the load solve. If the remaining stance or a future landing fails,
navigation stops. Each completed round trip ends with four walking feet
deployed and the other eyes back at their sockets.

These are local transitions. The initial and terminal stances should
be 120–190 cm in from the lip and aligned across it (4 cm lateral
tolerance). Opposite faces need a common component with an accessible
end along a body axis. A thin plate is probed at 3–72 cm; a deep
block at 240–380 cm needs space for four feet on the end. The height
search for a pull-up is 32–155 cm. These are search bounds; actual
reach, balance and swept clearance can rule out a move inside them.

#### Early push and catch (kickD, UE 5.9)

Rendered automatic gait, fixed 20 Hz, 24 cm plate. Angles are relative
to the start of each turn. The release and reach entries are the first
published frames of the paired swings.

| Event | Down | Back up |
|---|---:|---:|
| Rear pair lifts | 9.42° | 11.23° |
| First pair reaches | 27.59° | 28.49° |
| First pair takes load | 56° | 56° |
| Mean rate from release to catch | 18.27°/s | 17.91°/s |

On descent the rear feet released 59.66 cm before the lip, previously
24.64 cm. The first catch moved from 25 to 43 cm before the lip. On the
standard plate, speed around 180° rose from 4.37 to 11.32°/s in a 0.2 s
window. Rotation now occupies 17.20 s of the descent instead of 13.65 s,
overlapping the initial transfers. Round trip with walking: 61.65 → 60.60 s.

The near shaft now bends according to socket height; the withdrawing
wrist tucks from 23 cm out to clear the rim during the faster exchange.
The 30 cm shifted and 36 cm plates took 67.45 and 61.00 s respectively.
All six rendered turns stayed within 0.015 cm of their fitted circle
and tangents from lift-off. Sampled claw slip was zero.

Ctrl+1–5, 3 and 90 Hz were checked separately. The first Ctrl+5 observer
assumed a 1.5 cm load-line offset even for the long rear lever. The
corrected observer checks the residual moment during push-off and keeps
the original short-lever check on exit. The repeated run passed on all
three plates. At fixed 20 Hz the 206 m course took 687.00 game seconds
to X13661.85, matching all 797 road swing leaders from `arcF`. The
shortened course also reached its finish at 3 Hz.

Case 34 (weak plate) and the two blocked grips refused before motion.
Case 35 removed the pending grip during the reach: the body stopped
at X3101.84 on 4/6. In the installed **9 → Backspace** check the stand
took 61.02 game seconds. The first rear-release samples were 8.78° down
and 10.37° back; both catches were at 56°. The 28 beats included eight
pairs, with no measured slip in 4,250 samples. Frames, comparison and
receipts: `Saved/Kick_fcb73c78e2564561b39475c907b8283b/` (`Push.jpg`,
`Kick.jpg`, `summary.json`).

#### Previous semicircle and angular speed (arcF, UE 5.9)

Rendered PIE, automatic gait, fixed 20 Hz. The first hooks seat 25 cm
before the lip. The centre of the circle is 19 cm inside it at the demo
scale. To keep the first hooks in reach on thicker plates, the depth of
the six-foot pose below the mid-plane is the lesser of `72 + h/2` and
`102 − h/2` cm for measured thickness `h`. Sweeps, extension, joint-speed
and support checks still decide whether the whole stroke is possible.
The folding wrist approaches its socket from 32 cm out rather than
40 cm to clear the far face even at pursuit speed on the 36 cm plate.

| Thickness | Edge X | Radius | Max outward offset | Round trip incl. walking |
|---|---:|---:|---:|---:|
| 24 cm | 3155 | 100.96 cm | 81.95 cm | 61.65 s |
| 30 cm | 3170 | 103.46 cm | 84.45 cm | 63.15 s |
| 36 cm | 3155 | 100.96 cm | 81.94 cm | 61.65 s |

`check_edges.py` estimates the circle from the published shell positions
on the exit tangent and at maximum overhang. Maximum sampled radial
error was under 0.013 cm across all six strokes. All eight paired
transfers and both six-foot handoffs were observed on each round trip,
with zero sampled tip slip.

On the 24 cm outward roll the stationary interval at 180° went from
3.05 s to zero. In 0.2 s windows the peak fell from 56.48 to 45.99°/s.
Cruise was 44.53–45.99°/s, with 4.37°/s around the six-foot pose.
These are game-time samples; finite frame intervals still quantize the
published angles.

At fixed 90 Hz the longest repeated angle within either roll lasted
0.022 s. The 3 Hz course observer detects a bounded crossing of each
horizontal axis because a single frame can step past the exact angle.
The full 206 m course at 20 Hz took 687.45 game seconds, with 1,563 beats
and 1,599 limb transfers. All 797 road swing leaders matched the baseline.

After installation, **9 → Backspace** took 64.00 game seconds on the
stand. The observer recorded 4,257 samples, 28 beats including eight pairs,
and zero sampled tip slip. Both rolls stayed within 0.003 cm of the
reference arc and tangent. See `Arc.jpg`, `comparison.json` and
`summary.json` in `Saved/Arc_2840305512d74838bc5638de6ee4e62d/`.

#### Earlier full-turn measurements (orbitE, UE 5.9)

Rendered PIE, automatic gait at fixed 20 Hz and ×3. Times are game
seconds. The ceiling column covers both 120 cm walks and is included
in the total. Grip X is the shell position when the first two hooks
have seated, before the rear legs lift.

| Thickness | Lip X | Grip X | Ceiling | Total |
|---|---:|---:|---:|---:|
| 24 cm | 3155 | 3128 | 12.30 | 60.95 |
| 36 cm | 3155 | 3128 | 12.30 | 60.45 |
| 30 cm | 3170 | 3143 | 13.10 | 62.15 |

On the standard plate the centre was 96 cm outside the edge near 90°.
It reached (3194, −4200, 2403) at 180° and continued to (3192, −4200,
2399) as 1/3 seated. The shell was 32 cm inside the edge near 270°.
After the roll it settled at X=3000, Z=2366 and walked to X=2880.
The return restored all four floor wrist headings within 0.000001°.

Each rendered round trip used 26 limb transfers in 18 beats around the
edge, including eight pairs. The walk added ten single-foot beats.
The shell moved during all 28 beats. Across the three runs, sampled
loaded-tip slip was zero and planted claw bone displacement during
the turns was below 0.000001 cm. All six tripods registered load at
both half-turn handoffs. The earlier `rimG` timing below excludes
the ceiling walks and covers only half as much rotation.

On **T** at fixed 20 Hz, the two rolls at the 61 m mark took 41.70 s
without the extra ceiling walk. The next 7 m took 24.50 s. The body
reached the 206 m checkpoint in 692.10 s, versus 685.45 s in `rimG`.
All 797 observed leading-foot changes on the original road matched
`rimG`, with zero sampled tip slip. The four wrist headings after
the plate differed from the incoming headings by less than 0.000002°.
At the narrow passage (world X=4300–4600), peak lateral deviation
fell from 51.97 cm in `orbitD` to 1.25 cm. At fixed 3 Hz the shortened
100 m course reached `StandComplete` and the separate 24 cm plate
round trip took 83.67 s.

Blocking either the initial reach around the edge (case 23) or the
landing patch for the second pair (case 33) stopped the transfer
before the first lift. Both runs kept the shell at its starting
position on twelve floor tips.

On the 24 cm plate, Ctrl+1 through Ctrl+5 at fixed 20 Hz took 98.85,
64.55, 58.15, 54.60 and 54.25 s respectively. Automatic gait at 90 Hz
took 59.73 s. The edge sequence kept its eight pairs in every mode;
the cautious gait used 24 single-foot beats on the ceiling instead of ten.

In the main editor, **Play → 9 → Backspace** completed the round trip
in 65.42 game seconds and restored the arena camera. All 28 beats matched
the rendered 20 Hz sequence, including the ten ceiling steps. Both
six-foot handoffs were observed, with zero sampled tip slip across
3,572 stance samples. See `Orbit.jpg` for the six poses and
`comparison.json` for the road comparison in
`Saved/Orbit_89aedd6c7c3f49ffbb0f14cde2577a44/`.

#### Earlier two-quarter-turn measurements (rimG)

In rendered UE 5.9 PIE, automatic gait at fixed 20 Hz and ×3, the
24 cm round trip took 46.30 game seconds and the 36 cm variant took
46.10. Each had 108 sampled turning poses per direction. On the 24 cm
plate the nearest samples to 90° in both directions were 89.49°,
with the centre 96 cm outside the lip. At the end of the outward
command the centre was 234 cm below its start. Measured tip slip was
zero; the maximum change of a planted claw bone's world position
during either turn was below 0.000001 cm.

The two additional pair exchanges per direction let the walking feet
take over from the temporary hooks. Over the round trip this means
30 limb transfers in 22 beats (8 simultaneous pairs). The shell moved
on every beat. Case 23 blocked the first reach under the edge; slot
5 failed the claw sweep before the shell moved. Case 32 shifted the
free edge 15 cm farther away and changed the thickness to 30 cm.
The grip moved 15 cm with the edge and the round trip took 46.95 s.

The 24 cm stand passed Ctrl+1–5 at fixed 20 Hz. In automatic gait
at 3 and 90 Hz it took 65.33 and 46.11 s respectively. The 3 Hz
observer checked the two poses near 90° and the supporting tripods;
the full per-beat continuity checks use 20 Hz or higher.

On **T** at 20 Hz the 206 m checkpoint took 685.45 s versus 671.70 s
in `yawF`. From the 61 m mark to the return above the sheet took
42.40 s versus 39.45 s. The next 7 m took 20.20 s versus 10.10 s:
the first four steps out of the hooked stance were slower. All 797
observed lead-slot changes on the road after X=2660 matched `yawF`.
The 3 Hz run reached the shortened finish at X=3060. Both runs
recorded four paired transfers each way on the sheet and zero sampled
slip.

In the installed editor **9 → Backspace** completed the round trip
in 65.19 game seconds at variable cadence. The 22 beats matched the
rendered 20 Hz sequence, with zero slip across 188 contact samples.
The shell returned to (3000, −4200, 2600) at 0° on 0/2/4/6. Backspace
restored the arena spectator. See `Quarters.jpg`, `summary.json` and
`main_21b3a66709624a1198968e8bac01b544.json` in
`Saved/Rim_6d52fd5871cd4079b0ddfe0c0cc2b226/`.

#### Earlier continuous transfer measurements (parkH)

Matched UE 5.9 PIE runs, automatic gait, default ×3, fixed 20 Hz.
Times include stand setup, preflight, both directions and the change
of destination; planning time varies with CPU load. A moving swing
requires more than 1 cm of shell travel **between airborne samples of
the same foot**, excluding lift-off and touchdown. The separate stance
between orders is not a swing.

| Stand | Moving swings, riserC → parkH | Longest hold during a swing (s) | Round trip (s) |
| --- | ---: | ---: | ---: |
| **0**, 105 cm | 0 → 24/24 | 2.65 → 0 | 26.95 → 23.55 |
| **0**, 75 cm variant | 0 → 24/24 | 2.65 → 0 | 26.25 → 22.80 |
| **8**, 180° | 0 → 16/16 | 4.30 → 0 | 30.20 → 31.85 |
| **9**, 270° | 0 → 22/22 | 4.50 → 0 | 43.30 → 49.30 |

The first upper grip on the high step took load after 36.41 cm of
shell rise instead of 74 cm (75 cm step: 26.36 instead of 44 cm).
Both climbs started with a 5 cm dip. Both descents compressed 5 cm
below neutral height before settling. Peak pitch was 8.59°. Sampled
loaded tip slip was zero. The two turns took longer overall, but passed
through 90° at 67.77°/s and 48.92°/s respectively, up from 10.65°/s
and 7.19°/s (outbound, 0.2 s window). The plate crossed 180° at
54.24°/s instead of 7.90°/s.

On the 105 cm step, while the feet straddled the two levels and the
centre was still short of the lip, the high bank supported up to 56.4%
of body weight. The peak vertical reaction during
compression was 1.134 times body weight. The 95th percentile of the
absolute change in speed between frames fell from 47.11 to 15.96 cm/s.
These figures use the published contact forces and shell motion.

In `tools/native-staging/check_edges.py`, set `trace_motion=True` for
raw shell traces or `require_stroke=True` to also check for stalls,
backtracking on a step, early grip, compression and rotation through
the intermediate angles. Cases 17, 21 and 23 must refuse before motion;
20, 22 and 24 obstruct the low approach to exercise the assisted
fallback. Case 25 explicitly selects the ordinary 90° rotating step.
Case 27 removes the rear tripod's support during the unassisted pull
as the second front foot takes load. In this case 2/4/6 held the shell
while 0 replanted nearer the lip. The body advanced 8.95 cm horizontally
between the loss and the new contact, then finished both directions.

The rendered 20 Hz run and **Ctrl+1** through **Ctrl+5** passed on all
three stands. Across the continuous cases (including the geometry
variants, loss and 90 Hz checks), 642 of 642 swings moved the shell
in 27,986 sampled poses. Loaded tip slip was zero; the largest measured
shift of a held claw bone during the turn checks was under 0.000003 cm.
The assisted and ordinary rotating fallbacks still use separate beats.

On T, `require_stroke=True` in `check_walk_course.py` checks travel during
swings and the active gait on all ten edge orders. At ×3, both runs had
106 swings on those orders, all in gait 4, and zero sampled slip. The
four high steps (68.0–80.4 m, 48 swings) took 40.95 s instead of 49.75 s
at 20 Hz and 73.33 s instead of 81.00 s at 3 Hz. The 20 Hz run reached
the 206 m checkpoint at X=13661.85 in 703.00 s (1,603 swings). The 3 Hz
run finished at the shortened 100 m goal (842 swings). Both logged all
17 course events, restarted, switched to rolling and returned to the arena.

At fixed 90 Hz, `parkG` stopped on the return from the underside. UE
had discarded a 0.000083 cm root move. With sub-threshold moves combined
in the plan (`parkH`), the same pose checks passed. The 24 cm plate,
105 cm step and wall took 46.82, 22.99 and 31.30 game seconds respectively.
All 62 swings advanced the shell; the smallest travel within a swing
was 2.28 cm. The longest sequence of displacements under 0.001 cm
during a swing lasted 0.022 s. These are sampled poses at a fixed
simulation rate, not a measurement of rendered FPS.

The installed module passed **0 → 8 → 9 → Backspace** in the main
editor. At variable cadence the round trips took 25.53, 31.76 and
47.50 game seconds. All 62 swings moved the body (minimum 1.676 cm
between airborne samples); no loaded tip slip was measured over 7,360
observations. Each return reached the starting pose on 12 tips. The
camera returned to `SpectatorPawn` and PIE stopped. Separate regression
checks passed on stands 5–9 and 15–18 (console IDs), 512 arch transitions
and six load cases. See `Saved/Park_433595fd499c4864874614f909b3daaf/`
for `summary.json`, `motion.json`, `comparison.json`, `Stroke.png`
(before/after) and `Park.png` (rendered sequence).

### Suspended walk (8 and T, section 4)

`carryE`: before deploying under a nearby grippable roof the planner
tries the ordinary terrain solver for a short breach with a far bank.
Only a complete independent crossing is accepted. The 54 cm `short`
fixture now uses 16 ground swings and no upper movements. On longer
gaps the shell can advance during engagement and withdrawal, with
stationary world contacts and the same swept, joint and load checks.
The supported row can stay put for a second beat. If the next bank
disappears, a lasting ceiling transfer is tried before a one-beat hook.
Partial coverage, emergency recovery and turns can still require a
stationary transfer. Lean weighting is bounded independently of the
physical reaction forces.

On the rendered +X stand 8, 46 swings vs 62, zero stationary swings
vs 18, 65.45 vs 81.45 game seconds at fixed 20 Hz, and no sampled slip
or returns within 15 cm of the last four releases. The installed run
also advanced on all 46 swings, with 145 folded checks over 440 cm.
Archive: `Saved/Carry_0c1499387d6b4b8188ce724badceb366/`.

`thriftC`: `BeholderAssist` permits bracing but ordinary ground gait
has priority on a continuous, safe bank. Mixed stances try holding
one bank fixed (up to 65 cm from the proposed landing) and backtrack
through lift orders within a 24-attempt budget. Assisted motion records
four actual releases in component coordinates, shared across sockets.
Within 15 cm the planner penalises reuse and tries offsets of ±18 cm;
the preference resets on retargeting and does not forbid emergency reuse
or short steps in the ordinary ground gait.

The `floor` fixture covered 360 cm with no upper movement. Rendered 8
used 62 swings vs 78 in rolesD, no sampled returns within 15 cm of the
last four releases, and zero sampled slip. Main 8 folded the lower chains
over 420 cm. Shortened T at 3 Hz included tile loss during an upper swing
and recovery. Archive: `Saved/Thrift_7628d19e1ccc488f8e56fe581d3a5b48/`.

`rolesD` scores candidate support sets by projected socket coverage,
reach, bend, grip, retention and load. It prefers four distinct lanes,
tries alternative lift orders and can add a stationary safety hook if
the next three-foot support would fail. Up to twelve ranked sets are
tried. Extra contacts during a handoff accept load before withdrawal.
With partial coverage the planner can instead use the longitudinal
bank search. With a split footprint, the planner also probes the trailing
lanes for a real gap. The collapse, double-loss and impulse fixtures
explicitly request `BeholderReserve`.

Inside turns use the same socket cost and check the proposed four-foot
stance before starting the transfer. Travel direction ranks the leading
feet. The tilt uses the change from the loaded footprint so a wall's
permanent offset does not count as a missing side. Outside-edge
manoeuvres and moving decks retain specialised trajectory constraints.

In the installed stand 8 run, the settled sets were 0/2/4/6 → 0/2/5/7 →
1/3/5/7 → 1/3/4/6 → 0/2/4/6. Peak contact count was six tripods.
All lower chains were folded across 420 cm (175 samples). The rendered
run recorded 78 swings, no simultaneous swings and zero sampled slip.
Shortened T at 3 Hz crossed the same span. Archive:
`Saved/Roles_9b57e5bd386440f090390b04ffa60ec6/`.

For the adjacent-wall test, prepend `gait_wall_turn_fixture.py` to
`check_gait_stands.py` with `isolated=True`, `cases=[7]` and a fresh
`output`. The fixture requests front → side → front → floor after the
stand round trip. The wall sets were 4/5/6/7 → 2/3/6/7 → 4/5/6/7.

Each lower foot searches for a reachable patch that fits all three
digits. Without one it withdraws into its socket using the inside-corner
transfer. It stays folded as the body moves. A new floor contact must
pass the reach and grip checks before that foot extends again.

When an upper foot steps with only ceiling supports remaining, the body
leans away from the supported sockets. The planner weights their positions
by vertical reaction plus a geometric contribution. It lowers and rotates
the shell, solves the planted chains against their fixed world contacts
and checks acceleration, load and clearance. This is a planned movement,
not a free rigid-body simulation.

Console settings for upcoming steps:

| Command | Default | Meaning |
| --- | ---: | --- |
| `beholder.HangAngle` | 15 | Maximum lean in degrees |
| `beholder.HangDrop` | 20 | Maximum drop in cm |
| `beholder.HangAttack` | 0.25 | Requested lean time in seconds |
| `beholder.HangRecovery` | 0.5 | Requested return time in seconds |

The support distribution scales both maxima. Acceleration and joint
speed limits can lengthen the requested times. Set both maxima to 0 to
keep the shell level without changing which legs fold.

In `hangD` the installed stand 8 crossed X=3300–3660 on the ceiling.
All 586 suspended observations found all 41 points of each lower leg
at its socket. Peak tilt was 2.77° and peak drop 3.69 cm. The rendered
run checked lean direction for each of the four swinging legs. The
extended stand 7 excursion and 3 Hz shortened T also passed.
Archive: `Saved/Hang_b51d34c1855f4b9e97facf88ddcf1e54/`.

### Checking the walking course

The gap on **4** and **T** is 610 cm wide. The approach starts 130 cm
before the lip and ends 160 cm beyond the far bank. On stand 8 the
deck edges are at X=3130 and 3740; on T they are 3330 and 3940 cm
from the course start. The optional response fixtures restore the old
90 cm span in PIE before applying their own perturbations.

In `gapB`, the main editor run of **8** covered 255 cm with only
ceiling contacts. Slots 1, 3, 5 and 7 all stepped during this interval.
At X=3900 the body rested on twelve floor tips. The rendered stand
recorded 123 transfers and zero sampled slip. At 3 Hz **T** crossed
the gap and completed the shortened course, including tile loss and
recovery. See `Saved/Gap_ba5bbd6c4df64293a6a3fa398ef70a21/`.

### Проверка финиша трассы

В изолированном `StrideParity` на `Lvl_ThirdPerson` задать каждому запуску
свой `tag`. [`check_walk_course.py`](../tools/native-staging/check_walk_course.py)
с `end_x=13660` (мировые см) проверяет отмену загрузки, состав подуровня,
проход одним Бехолдером через 13 участков до контрольной отметки, повторный
запуск `T`, переход на `R` и возврат на арену.

Для проверки завершения [очереди желаний](BeholderDynamics.md#очередь-желаний-на-трассе-t)
передать `short_finish=True`, `end_x=3060`. Только в первом экземпляре
подуровня в PIE финиш перемещается на 4 м за стык с дорогой. Через 100 м
от старта должны выполниться `StandComplete`, `SelectedGoal=22` и `Reached`
при нулевых скоростях и 12 нагруженных когтях. Указатель в карте не меняется.

[`check_gait_start.py`](../tools/native-staging/check_gait_start.py) с
`cases=['finish']` ставит обычного Бехолдера за 4 м до настоящего финиша.
Так проверяется прибытие на дальнем конце дороги. Для подтверждения всего
маршрута нужен непрерывный проход от старта до точки 27.

### Проверка внешних углов

Для внешних прямых углов использовать [проверки на текущей модели масс](MovementChecks.md#внешние-прямые-углы-блока).
Сценарии ниже относятся к прежней модели сил и углов. В частности,
`check_edges.py` сравнивает тягу при весе 4 900 Н и ожидает старую
ориентацию стенки.

`tools/native-staging/check_edges.py` takes a fresh `tag` and `cases`
in the isolated copy. Cases 12–14 exercise the three round trips.
15 lowers the step to 75 cm, 16 thickens the sheet to 36 cm, 17 removes
grip (expected refusal before movement), 18 uses automatic surface
selection, 19 requests the opposite face of a 340 cm block directly,
and 20 removes a loaded tile while the second upper hook is airborne.
21 blocks the path of the shell and 23 blocks the eye as it rounds the
sheet. 22 and 24 remove the support under one digit of the first upper
hook, respectively while the second hook is airborne and after the
first lift with a walking leg airborne. Cases 20, 22 and 24 obstruct the
low weight shift to exercise the assisted fallback. Cases 14, 15 and 18
verify the upper legs stay folded on both trips. 25 sets the threshold to 90°
for the conventional rotating step. 26 rotates the starting shell
by 90° about +Z to change which two sockets reach the wall first.
32 moves the thin plate's edge 15 cm away and thickens it to 30 cm.
33 covers a landing site of the second receiving pair and nearby
alternatives. The transfer must be refused before the first lift,
even though the first hooks can reach the underside. Case 34 weakens
the sheet so it cannot carry the two-foot phase. Case 35 removes the
future grip during the reach: the body must hold on 4/6 without sliding.

On the plate, the observer unwraps the angle through both half-turns,
checks the four simultaneous grips at 246–254° and follows the planted
claw bones. During each two-foot interval, all six tips must stay on
the same broad face. During push-off and braking a row can switch from
pushing to pulling as the effective load line crosses the other row.
The force and moment checks remain active through that crossing. The
two ceiling walks are measured separately from the edge transfers.

Only 12–14 are stand IDs. In addition to digit positions, normals,
forces, shell position and acceleration, the flip checks follow all
eight physical roots, the twelve claw bones on the four pivot legs and
the folded chains. `render=True` captures selected poses in a rendered host.

### Earlier 270° thin plate verification (sheetD, UE 5.9)

At fixed 20 Hz `sheetD` took 43.40 s on the 24 cm plate and
43.65 s on the 36 cm plate. The observer sampled 103 and 105 poses
respectively during each rotation, verified the direction and both
loaded pairs, and checked the 41 points of each retracted rear leg
on the way out. No planted tip moved between samples. The largest
displacement measured at the claw bones during either rotation was
under 0.000005 cm. Both runs finished at the starting pose on twelve
tips. The end cap carried no contacts.

The rendered 24 cm run took 43.35 s versus 51.20 s for `tempoE`.
Counting each foot entering the loaded set after deployment, the
two 20 Hz traces recorded 18 and 36 landings respectively. The old
case 23 obstacle, 65 cm beyond the lip and 101 cm off centre, missed
the new inner lane. The same 5 cm cube on the new path (39 cm out,
65 cm off centre) blocked the claw sweep of slot 5 at preflight;
the body stayed at the start on twelve tips. Cases 12–26 include
both plates and the separate outside corner at the 90° threshold.

On the shortened 100 m T run at 20 Hz and 5×, the thin plate took
40.30 s from arrival to return (246.20–286.50 s). The same body
continued across the pull-ups to the temporary finish, recording all
17 events and no sampled slip. The check tests the four feet on each
arrival once, before the following command starts unloading a foot
at the same shell position. Before the timing fix, `sheetC` also
reached the temporary finish at 3 Hz and passed stands 5–9 and roll.

The first installation (`sheetC`) completed **G** in the main editor
but took 184.47 s. With the shell already turned, some transfers of
4/6 took tens of seconds. At fixed 90 Hz the same build had not
reached the underside stance after 75 s. `FrameBudget` smoothed the
available time down below the next sample's joint-limited duration
even after credit saturated. The edge path now allows the next
preflighted sample when accumulated time covers it. It still subtracts
the full duration, preserves contact and airborne boundaries and
performs the live checks.

At fixed 90 Hz `sheetD` completed in 43.07 s, with 466 samples per
turn and no measured tip slip. In the main editor **G** completed
in 56.16 game seconds with variable frame times. Each of the four
post-turn transfers of 4/6 had a sampled airborne interval of 1.67 s.
**Backspace** returned to the arena spectator; PIE stopped with no
dirty packages. See `Saved/Sheet_aed2fdb06c3841ceb5ca0d84eda29918/`
for `summary.json`, the main trace and the five rendered poses in
`Sheet.png`. The first installation and its trace are archived under
`Saved/Sheet_7b1b8f512a7847bca7d02a34e2679631/`.

### Clockwise half-turn verification (tumbleC, UE 5.9)

In the 20 Hz isolated **F** round trip, 5 and 7 had taken load with the
shell centre at X=3085, **70 cm before** the lip. The camera looks from
+Y so +X is right. The observer checked the positions of all eight roots
in body space; as the shell's up vector turned toward +X, the roots of
4 and 6 passed more than 38 cm below the centre.

| Phase | On top | On the wall |
| --- | --- | --- |
| First two hooks loaded | 0, 2, 4, 6 | 5, 7 |
| Rear legs folded; shell turns clockwise | 4, 6 | 5, 7 |
| Half-turn complete, before either edge foot lifts | 4, 6 | 5, 7 |
| Descent | — | 4, 5, 6, 7 |
| Return, rotating back | 0, 2 | 4, 6 |
| Standing on the deck | 0, 2, 4, 6 | — |

There were 124 intermediate tilt samples on the way down and 126 on
the way back. Measured slip of continuously loaded tips was zero.
The maximum displacement of a sampled claw bone on the four planted
legs during the outward handoff was under 0.000004 cm. The whole trip
took 52.65 game seconds. At 90° starting yaw the wall group changed to
0, 1, 4, 5. A single command to the underside of a 340 cm block and
the reverse command also succeeded (107.50 game seconds).

All 15 isolated cases (12–26) passed, including the expected refusals
for missing grip, a blocked shell and a blocked eye. At `MaxStepAngle=90°`
the same corner used the conventional step on 0, 2, 4, 6. The checks
also covered stands 5–9, rolling, 512 arch transitions and six load cases.

At 3 Hz the shortened **T** run caught the +Y wall on 3 and 7 while 2
and 6 held the deck. It reached the underside on 1, 3, 5, 7 and came
back up with the floor contacts straddling the centre. The same body
continued over the sheet and both steps to the temporary finish 4 m
along the road. The separate tile loss and recovery happened earlier
in this run, before the outside turns.

The rendered round trips on 12–14 passed. `Turn.png` shows six side
views of 12: the numbers follow the sockets, the matching rings mark
the centroids of the three loaded tips. The camera follows the shell,
so fixed world contacts move across the image. From frame 2 through
frame 5, foot 6 stayed at (3121, −4112, 2495) and 7 at (3155, −4124,
2427) cm, rounded to the nearest centimetre.

After installation, **Play → F** completed the round trip in 62.89
game seconds in the main editor. Both the edge pair (4, 6) and wall
pair (5, 7) had zero sampled slip during the turn. All twelve floor
tips were loaded again on return. **Backspace** restored the arena
spectator. PIE ended with no dirty packages. Frames, source, previous
DLL and `verified.json`: `Saved/Tumble_d0de7907f6bb417692848ee8729eca63/`.

### Previous quarter-turn verification (pivotG, UE 5.9)

In the rendered 20 Hz round trip on **F**, the leading pair took load
at X=3077, **78 cm before** the edge at X=3155. The following sets are
from the contact trace; each number identifies one physical leg with
three loaded claws.

| Phase on the outward trip | On top | On the wall |
| --- | --- | --- |
| Both early hooks planted | 0, 2, 4, 6 | 5, 7 |
| Shell rotates past the lip | 0, 2 | 5, 7 |
| Deeper hooks take load | 0, 2 | 1, 3, 5, 7 |
| Wall stance | — | 1, 3, 5, 7 |

The observer followed all eight roots in body space. Across the
outward turn, the six loaded claw bones on 5 and 7 moved less than
0.000001 cm in world space, with zero measured contact slip. At the
wall all 41 points on each of 0, 2, 4 and 6 were at their sockets.
The return restored the original four floor tripods at (3000, −4200,
2600). `Flip.png` marks socket 7 in red and its grip in turquoise.
The camera follows the shell, so the fixed grip moves across the image.

All 15 isolated cases (12–26) passed, including the three expected
refusals before movement. With a 90° starting yaw the early pair was
1 and 5. With the threshold raised to 90° the original walking feet
carried the body on the wall. A single order to the opposite side of
a 340 cm block completed both turns and the return order reversed them.

On the 3 Hz shortened **T** run, 3 and 7 caught the +Y face first.
The observer saw both turns down the 310 cm block and both turns back,
then the thin plate, pull-ups and 4 m of road to the temporary finish.
The full straight was not part of that run.

Stands 5–9, rolling, 512 arch transitions and six load cases passed.
All 46 swings on stand 8 advanced the shell, with the lower feet folded
for 440 cm. In the main editor **F** completed the round trip in 90.88
game seconds. The observer counted 64 intermediate tilt samples on the
outward turn and measured zero slip at the six early contacts.
**Backspace** restored the arena spectator. PIE ended with no dirty
packages. The source, previous DLL, checks, `verified.json` and
`Flip.png` are in `Saved/Pivot_001c439d32e843ff9543bffff5b3806e/`.

### Inside corner verification (phiB, UE 5.9)

For a threshold comparison in an isolated PIE copy, set `isolated=True`,
`cases=[7]` and a fresh `output` path. Run `gait_angle_fixture.py` before
`check_gait_stands.py` in the same script, with `tilt=70.`, `heading=0.`
and `phi=70.` or `69.`. Use `python tools/review_gait_stands.py <output>`
to check the recorded support planes, physical slots, forces, moments
and movement of continuously loaded claws.

| Turn of normal | Max Step Angle | Observation |
| --- | --- | --- |
| 70° | 70° | Eight transfers there and back, only 0/2/4/6. |
| 70° | 69° | Twelve transfers with a change of feet, upright shell. |
| 75° at yaw 10° | 65° | Switched feet on the inclined plane and returned. |
| 90° | 70° | At yaw 90° the wall set was 2/3/6/7; at yaw 180° it was 0/1/2/3. |
| 90° | 90° | The shell turned with the four original feet all the way to the ceiling and back at 3 Hz. |
| 105° | 70° | Transferred onto the overhang and returned upright. |

In the rendered 20 Hz stand 7 run the shell climbed 80 cm and returned
in 56 transfers. The first 20 cm pull took place with four floor tripods
and two wall tripods. The observer compared 12,519 loaded digit samples
to claw bone landmarks, allowing for the 0.8 cm penetration on gripping
surfaces. Maximum error was 0.00142 cm and maximum sampled slip was 0 cm.
A wall strength of 0.02 and a separate obstruction above the shell both
stopped the move with all twelve floor tips still supporting the body.
The untagged round trip with the wall rotated 8° succeeded. Rotating the
same close wall 10° blocked slot 6 during **initial deployment**.

In a separate run the ceiling goal was moved to X=2880, 120 cm away
from the start in X. The shell rose 80 cm, traversed to the goal and
returned via the ceiling and wall (92 transfers). At the recorded
settled wall and ceiling positions, each of the four non-working
limbs had all 41 local points at its socket. The return to the floor
restored all four lower tripods.

The continuous course reached X=13660.11 at 20 Hz (206 m, 1,778 primary
swings). The 812 slots on the old road matched the previous order.
The 3 Hz shortened finish and the separate last 4 m to the original
finish passed. These checks do not cover the full 20 km straight.
Stands 5–9, rolling, 512 arch transitions and six load cases passed.

In the main editor, **T** loaded 33 actors, **C** switched to the
spectator and back, and **7** completed the five support sets in
order. The 1,795 stand samples captured the initial wall grip before
lift and the six-leg push. **Backspace** unloaded the stand and restored
the arena spectator. The editor ended PIE with no dirty packages.
The only updated content asset was `BP_BeholderEight`. Receipts, the
previous Blueprint and DLL, and `phi_sheet.png` are in
`Saved/Phi_a4e5d49a888940959e8c62d83760bc3f/`.

### Thirteen-section course verification (edgeG, UE 5.9)

At fixed 20 Hz the same body reached X=13660.11 from X=−6940, **206 m**
along the course axis. The observer recorded 1,778 primary swings,
9–24 loaded tips and a maximum frame displacement of 8.46 cm. All
eight slots swung in the edge section. All 812 swing slots after the
join matched the previous obstacle course in order. The fixed 3 Hz run
completed at the temporary finish X=3060. A separate 4 m approach
reached the original finish at (2001457, 8372) with twelve loaded tips.
The 20 km straight was not run end to end. Restart, unload, switching
to R, stands 5–9, rolling, 512 arch transitions and six load cases passed.

At 20 Hz with rendering, stands 12–14 returned to the original stance.
On 14 the two upper hooks (5 and 7) took load on the upper deck while
the shell was still at its starting position; 1 and 3 braced the return.
All loaded normals pointed up on the pull-up and descent. The 3 Hz
variants included the 36 cm sheet, direct double corner on the 340 cm
block, 75 cm step, automatic selection, refused grip and lost rear tile.
The maximum observed displacement of a continuously loaded tip was
0 cm. Forces and moments were checked using the reported contact points,
not measured from rendered mesh vertices.

The shell and eye obstructions were refused in preflight with twelve
tips still loaded. In both upper hook losses the other feet took the
load, slot 5 unloaded and the round trip completed. An earlier 38 cm
test tile also carried a **future** landing of slot 0. Removing that
tile stopped the route; a control run confirmed both placements. The
10 cm tile isolates loss of just the current grip. The planner does
not search for a replacement path over missing future terrain.

The first editor session ended before Play. The reopened editor loaded
the verified DLL and retained the camera transform. In the main project,
**T** loaded the 33 actors and began walking; **C** switched to free
flight and back. All three stand commands then completed their round
trips, each ending upright on twelve tips. **Backspace** restored the
arena spectator. PIE ended with no dirty packages. Reports and the five
rendered views are in `Saved/Edges_c6e4f38f0c2d4133b6f09d8bff7d0045/`.

### Earlier six-section course verification (trailC, UE 5.9)

The first joined prototype reached the recovery but tried to brace
again at the deck-to-road seam. The overhead grip now ends beyond the
last recovery placement, out of reach at the seam. `RequestNavigate`
also resets `Pace`; the stand restores it after the request is accepted.
In trailC the initial 4 returned to automatic pace for the steps.
Since tempoE the selected pace continues across sections.

At fixed 20 Hz, one body went from X=−3340 to X=13660.11 (170 m),
with 1,390 observed primary swings, 9–24 loaded tips and a maximum
inter-frame movement of 8.47 cm. The three pads, inversion, return,
and overhead crossing were observed. Slot 0 lost its support while slot
4 was airborne and replanted 10 cm lower after slot 4 landed.
The original road section matched all 812 previous swing slots in order,
including the 55 cm climb and 44 cm crouch. The rendered run reached
X=4670.64. The body was visible beside `BP_ObjectToSearch8` at X=4530.
Both runs restarted T, switched to R and returned to the arena.

At fixed 3 Hz the shortened finish completed at X=3060 on twelve tips.
The separate final 4 m reached the real finish at (2001457, 8372) on
twelve tips. These runs did not traverse all 20 km. Stands 5–9, the
steering roll, 512 arch transitions and six load cases passed.

After the authorized camera save, the first editor session lost its
bridge before Play. The reopened editor loaded the verified DLL and
the saved camera transform. **T → C → C → Backspace** in the main
project reached X=2807.18 on the road, unloaded the course, and restored
`SpectatorPawn`. PIE ended with no dirty packages. Evidence and views:
`Saved/Trail_550aeb2ffb5344d48774c27cbc463aad/`.

### Road cleanup (before the continuous course)

For the cleanup, two isolated runs at 20 Hz compared the original and
trimmed maps from X=2660 to X=13660.11. All 812 swing starts matched
in leg and body position. All 2,445 distinct loaded claw placements
matched in position and supporting actor. The comparison uses events,
not elapsed time: planning waits can vary. Disabling only the opposite
wall left the 146 swings between X=3850 and X=4850 unchanged; disabling
`BP_ObjectToSearch8` reduced that count to 83. The `edited` start fixture
recreates the old 19-sphere layout only in its temporary PIE world.

The rendered check reached X=4801.39, restarted the stand, switched
to R and returned to the arena. At X=4530 the remaining near wall
blocked the original tracking camera.
The sphere, step and historical `edited` start checks passed. Only
`Lvl_BeholderWalk.umap` changed in Content. Before and after maps,
contact records and screenshots: `Saved/TrimWalk_96af59f5c9494b6b9abbf0fc853403ee/`.

### Original transfer (before cleanup)

In the isolated UE 5.9 copy, `laneE` walked from X=2660 to X=13660.11
at a fixed 20 Hz. The observer recorded 812 swings with no consecutive
repeat and 9 or 12 loaded tips per sample. The body climbed 55 cm,
lowered 44 cm under the panel, went around the wall, and crossed the
grades, cylinders, spheres and descent rails. On the descent slot 6
used 75% of the original fold amplitude (samples 12349–13642).
The rendered check followed the first 67 swings, restarted on a new
level instance, switched to R and returned to the arena. A separate
4 m approach reached (2001457, 180) with 12 loaded tips, both results
2. These runs cover the obstacles and arrival, not all 20 km in one run.

The same build passed 512 arch transitions, six load cases, the level,
high, pipe, missing-ground and straight-road starts, the arena boundary
stop, two melee hits with withdrawal, stands 5–9 and the steering roll
with eight observers. After installation, the first main observer stopped
before sending a key because it parsed the world path as JSON. After
reopening the editor, `main_5d9327d3bbc74aa2806dfd9c40531538.json`
recorded **T → C → C → Backspace**: 41 course actors, walking up the
first block to X=3412.74 with 12 loaded tips, unload and return to the
original `SpectatorPawn`. PIE ended with no dirty packages.

Archive: `Saved/WalkCourse_9748d786264147bcb3c5690ba5634bc6/`.
`before/` contains the 40 old external actor packages and the arena
navigator. The only new Content file is the course map. The navigator
was the only retained package that changed. The other 484 files,
including `Lvl_ThirdPerson.umap`, matched the original hashes. On reload
the 40 transferred actors matched the original meshes, materials and
collision profiles, with maximum coordinate delta below 0.000001 cm.

## Rolling lane (UE 5.9)

On `Lvl_ThirdPerson`, start **Play**, focus the game viewport and press
**R**. The arena body holds its initial four-foot stance. The transient
stand has a separate body and a level track with marks every 50 cm. **C**
switches between following and free flight. **R** starts a fresh run;
**Backspace** removes the stand and restores the previous view. The console
equivalents are `beholder.Stand 10` and `beholder.Stand 0`.

On the 30 m lane the default steering request takes the body to one
side of the centre stripe and back. Set `beholder.RollSteer -1` before **R**
to mirror the request, `0` for equal thrust, `1` to restore the default.
`beholder.RollGrip` sets the rolling contact's coefficient of friction
(default 0.65). `beholder.RollInvert 1` adds half a turn before stopping
on the runoff; `0` restores the normal finish. These values are sampled
when planning a new run.

`GaitRoll.inl` extends deployment for this stand only. The main iris closes
on four supports. After full closure the body begins accelerating and
rotating as it lowers. Seated eyes hand off observation as their sockets
pass over the top. The main eye selects a clear face after braking. See
[rolling vision](BeholderEyes.md#обзор-при-качении-на-стенде-r).

At 144 Hz, `GaitRollDynamics.h` integrates horizontal velocity, angular
velocity and quaternion orientation. Each stationary tripod contributes
an impulse `J` and an angular impulse `arm × J` per unit mass, with specific
inertia `0.4 R²`. The support height `h` bounds the shell and closed claws
using all four vertices of each of 24 digits, plus 2 mm clearance. The
solver accounts for changes in gravitational potential, rolling resistance
and yaw friction. The contact impulse that would remove slip is capped by
the available normal impulse times grip; residual slip carries forward.

The initial rear push is followed by alternating short and long coasts.
At each opportunity, the planner selects a rear-facing socket on each
side. It skips the stroke when the energy reserve exceeds 94% of the
target for 134 cm/s. The reserve includes gravitational potential as the
closed claws lift the centre. If energy is low, the two tripods share
the thrust, applying unequal loads to correct course.
The requested heading only changes the force split. The forward pair
brakes by absorbing the remaining energy and stays planted while the two
nearest usable rear sockets extend to the new stance. The quartet is
selected in world space, so an inverted body rises on the former upper
legs. Selection checks section readiness and excludes a limb busy with
melee; it does not simulate individual limb damage. A second pass builds
the 40-link reach and simultaneous
retraction against the integrated socket transforms. `RollMotion` reports
world velocity (cm/s), angular velocity (rad/s), slip (cm/s) and push count
during the guarded phase. `ClawContacts` resolves the reactions into toe
forces. `FootShares` reports vertical reactions in body weights during the
roll; the envelope carries the residual load. `StanceValid` returns true
when all four tripods take over.

This is a planned, swept kinematic motion with an energy model. It uses
the existing pose owner and does not turn on Chaos simulation for `Shell`.
Deployment checks the route before moving; each tick rechecks the deck,
planted toes and swept path through every intervening sample. A new obstruction
stops execution at the last accepted pose. This guard is separate from the
planned braking stroke. Arbitrary slopes, recovery from an arbitrary
orientation and autonomous selection of the next gait are outside this stand.

The R stand publishes the body and claws in the world timer phase, before
the head rigs run in `TG_PostUpdateWork`. Publishing in the post-actor
hook instead made the retracting arm carry the previous frame's digit
pose. The timer checks the current controller and stand body before use.
The rise ends with a blend of quintic and cubic easing so that even the
last 1/144 s step exceeds `SceneComponent`'s location equality threshold.

### Checking the rolling lane

`tools/native-staging/check_roll.py` runs in an isolated `StrideParity`
editor on `Lvl_ThirdPerson`. Supply a unique `tag` and a `case` in the
script preamble. Use a fixed 20 Hz game clock for `render` and `invert`
(both offscreen), `mirror`, `straight`, `slip` (grip 0.39), `screen` (occluder beyond the
finish) and `block` (PIE-only cube moved into the path), 3 Hz for `slow`.
The observer sends R, toggles C twice and uses Backspace to return. It
records one row per game time, not per Slate redraw. The rendered check
compares actual bone-tip landmarks with the commanded orbits and planted
world targets, and displacement with integrated horizontal velocity.
The slow case checks that even a frame spanning many poses
respects the terminal orientation before zero-length seating. Near closure
the planner sends the exact closed pose below 0.001 opening fraction, as
in the initial deployment: almost coincident points cannot reliably define
the eyelid plane.

To check that the feet can actually steer, form the horizontal moment
`T = sum((tip - bodyCentre) × force)` from the six loaded claw contacts.
For horizontal unit spin axis `u`, the projections `T · u` and
`T · (up × u)` measure drive/braking and signed turning respectively.
Forces are reported in body weights, so the moment is in body weights
times cm. These are the leg contributions only; ground friction and
resistance also act in the integrator.

**UE 5.9 `torqueE`, 20 Hz offscreen (2026-12-22).** At the first
rolling contact the body was 5.000 cm ahead, turning at 0.200 rad/s with
5.730° already covered and moving at 10.000 cm/s. Nine successive thrusts
alternated slots 0/2 and 5/7. Each increased both speed and spin. After the
first thrust, coasting speed stayed above 60.81 cm/s until the brakes took
over. Across 504 consecutive unloaded sample pairs, the horizontal spin
axis drifted by less than 0.01° per pair. With asymmetric pressure it
turned to +8.02° and then −8.02°. During braking on 4/6 the observed
mechanical energy fell at every sample. The final pose was 2947.597 cm
ahead and 3.212 cm off the stripe after nine turns. Independent 20 Hz
integration of velocities differed from net displacement by 4.374 cm
and from projected rotation by 5.56°. Equal thrust produced no sideways
travel over 2918.242 cm.

The normal and mirrored lateral extrema were +94.961 and −95.043 cm.
Lowering grip from 0.65 to 0.39 increased peak sampled slip from effectively
zero to 41.285 cm/s. At 3 Hz the normal run reached the same final pose.
The rendered inverted run covered 3110.169 cm and 3420.057°, finishing
on slots 1/3/5/7. Both rendered runs had a minimum seated toe gap of
0.200 cm and a maximum bone-to-command tip error of 0.00264 cm. A block
added at 172.74 cm stopped motion at 291.59 cm via the slot 4 claw sweep.
Arch parity (512 transitions, six load cases) and stands 5–9 passed.

**Main Play, installed `torqueE`.** All nine pushes, the overlap of descent
and spin, the 2947.597 cm finish, 12 tips on 0/2/4/6, restored view and
zero dummy hits matched the isolated run. Measured peak drive and braking
moments were +34.81 and −18.89 body weights × cm. The turning component
spanned −6.59 to +6.60; its sign agreed with the change in spin axis on
each steering stroke. The first editor launch ran out of temporary disk
space during shader compilation. After relocating build intermediates,
the editor loaded the verified DLL with session temp files on D:. The
initial export rejected a nested import; `torque_collect.py` recovered all
2034 samples of the completed run from memory before stopping that PIE.
See `Saved/Torque_91becf46899f4a178570933ebb4619cb/` (`summary.json`,
`samples.json`, `Rolling.svg` and isolated reports). Fixed-step runs are
checks of the motion, not rendered FPS measurements.

**Earlier straight stand, UE 5.9 `rollE` (2026-12-22).** Receipts:
`Saved/Roll_2d1916f5787e4d388c424eb0b48ada0b/`. Arch parity passed 512
transitions and six load cases. The 3 Hz and rendered 20 Hz runs both
finished at 648.486 cm, 720°, four loaded tripods and 105 cm centre height.
At 20 Hz, 10 samples showed rear drive and 13 front braking. All 328 points
were seated throughout 74 sampled coasting poses (145°–575°); minimum
clearances there were 7.854 cm for the lids and 0.200 cm for the tips.
Across all phases the minimum lid gap was 0.210 cm. The maximum sampled
bone-tip error on planted targets was 0.00142 cm; integrated distance differed
by 0.065 cm. A cube inserted at 173.47 cm of travel triggered a claw guard
at 293.19 cm. Stands 5–9 all finished. After the clean restart, main PIE
confirmed the same distance, rotation, both powered pairs, 12 final tip
contacts, restored view and zero dummy hits. The editor was left out of
Play with no dirty packages. Fixed-rate tests do not measure rendered FPS.

## Melee demo (UE 5.9)

The placed `Beholder_Gait_Demo_Controller.DemoDestination` points to
`CombatDummy_Manny`. Automatic approach and attack are paused by default.
Set `beholder.MeleeDemo 1` before Play to enable them for the arena body;
restore `beholder.MeleeDemo 0` before the next Play to return to the idle stance.
`Beholder_Navigation_Goal` belongs to the [T stand](#walking-course-ue-59).
The arena boundary fixture uses a temporary PIE marker instead.

The demo binds the selected training dummy at deployment. A nearby approach
searches for a complete ground route to a clear stance on a 220 cm radius
around the target. At rest it ranks the four upper sockets by distance to
the torso and aims the closed claws at the first visible point on the
skeletal mesh. The four lower feet carry the body. `GaitMelee.inl` builds
80 outbound poses and their reverse. The limb extends along the socket
axis, turns as a straight shaft and accelerates toward the torso. The
planner checks the entire window before moving and repeats world checks
during execution. A sweep of the closed tip (4 mm radius) on the impact
slice must hit the same actor and
identify a bone. Only then is `ApplyPointDamage` issued, once per lunge,
with 260 base damage. The target's normal zone multipliers still apply.

After impact the limb retracts. While the dummy is down, its simulated
root movement does not count against the navigator's 128 redirects.
The demo waits for it to stand before attacking again. Obstructing the
lunge cancels the hit; the return uses the already travelled section of
the path in reverse, with live checks. `HaltNavigation` stops the command
and holds the last accepted pose. The target is explicitly
assigned, without autonomous searching for other enemies.

`tools/native-staging/check_melee.py` runs in an isolated `StrideParity`
project, one session per `case` and unique `tag`. Use `render` for the
four-hit cycle and the animated claw-tip check, `block` for an obstacle
inserted during extension and removed after withdrawal, and `stop` for
an explicit halt. These tests observe the dummy's native damage counter;
they do not inject damage. The obstacle is moved only in the PIE world.

`meleeC` (2026-12-21), `Saved/Melee_c73ff86ebb65443a8153bffc0a9939ad/`:
512 arch transitions and six load cases passed. In rendered 20 Hz PIE,
slot 5 hit `spine_03` four times (740 → 480 → 220 → 0 HP), returned
to the socket after each hit and the dummy reset to 1000 HP. All 41
points were collinear at impact. The sampled `Circle_004` tip matched the
model within 0.001 cm. The mid-lunge blocker prevented damage and the
limb withdrew; two subsequent hits landed after removal. An explicit halt
held 26.72 cm extension for three seconds with zero hits.

After saving only the controller's external package and restarting,
ordinary Play reached (−219.40, 16.30, 105.00) from the placed start.
Slot 5 extended 160.62 cm and hit the torso for 260 damage. Each of
0/2/4/6 carried 25% at impact. The observer saw withdrawal and the
dummy upright at 740 HP before ending Play. The main run sampled one
hit; the full reset was verified in the isolated copy.

## Arena and training target (UE 5.9)

The placed start is **(−470, 320, 134.998)**. In the arena boundary test
the temporary target is almost 20 km away and elevated relative to this floor. Outside the 800 cm local
search range an untagged order uses the ground footprint regardless of
that elevation. The narrower face search is a bypass only if the route
actually changes supporting face. If both local exits are blocked, a
long-range order can advance to a reached, checked grid cell at least
one cell closer to the exit. It brakes there and searches again. A wall
across the entire floor still ends navigation with −4 and a valid stance.
Partial travel never reports that the marker has been reached.

The old step profile on stand 6 brought links 36 and 39 closer than the
new shaft diameter. During an elevated swing `Cycle` now tests that
profile before accepting the stride. `Cruise` can then try its arch or a
shorter cycle without first abandoning continuous walking. The normal
preflight and commit checks still run. In the focused 20 Hz replay the
840 cm stair course finished in 28.35 game seconds (the first thick-shaft
build was still at 523 cm after 160 seconds of recovery steps).

`CombatDummy_Manny` at **(0, 0, 0)** has the `BeholderCombatDummy` actor
tag. At world initialization the plugin attaches `UBeholderCombatDummy`
to tagged skeletal mesh actors with a pelvis physics body.

В Play навести центр камеры на манекен с расстояния до 18 м.
**H** наносит 50 единиц базового урона, **Shift+J** — 400. Подходит любой
Shift. Манекен должен быть первым объектом на луче видимости. Оба удара,
как и луч глаза, используют `ApplyPointDamage`.

The hit body's zone multiplies damage: head ×2, torso ×1, arms ×0.65,
legs ×0.8. Generic damage goes to the torso. The floating display shows
HP, hit count, last zone and damage. A light strike simulates the struck
branch for 0.45 s. A hit of at least 250 after weighting drops the whole
body for 2.5 s. Recovery returns to the saved idle transform and keeps
remaining HP. At zero HP the target resets to 1000 after 4 s. Counters
last for the Play session. Recovery is a reset, not a get-up animation.

`Config/DefaultEngine.ini` sets the **project-wide** `MaxPhysicsDeltaTime`
to 0.1 s instead of 0.003 s. This is the amount of elapsed time admitted
per frame, not the solver timestep. Async Chaos remains enabled. At
20 FPS the previous cap admitted only 3 of 50 ms, so a game-time recovery
timer could expire before the first visible reaction. Below 10 FPS
physics can still lag game time.

For replay use an isolated `StrideParity` copy of the current level with
the same Config, Content and plugin, one PIE session per scenario. Set
`tag` to a unique file stem before running `tools/native-staging/check_combat_dummy.py`
or `check_arena_gait.py`. The latter takes `case` = `route`, `wall`,
`root` or `shaft`. The last two move a **PIE copy** of a cube into the
new contact layer of limb 0 and check that the next pose is refused
without advancing. Check the log for `Surface world slot 0`. The separate
`GaitSweepProbe.cpp` tests root/root and staggered root/shaft peer
clearances, including an approaching pair.

`arenaF` (2026-12-21), `Saved/Arena_8ee068f0756b4708b931b37cebaf7785/`:
512 arch transitions, six load cases, 25 peer comparisons, five tapered
checks and six invalid inputs passed. At 20 Hz the two starts (X −470
and 1360) finished at X 1681.99 and 1680 respectively, with a valid
stance at the blocked end. Both injected obstacles stopped the next
commit at the injection pose. All five stands passed independent review
(56,865 sampled tip observations). Rendered PIE confirmed the four hit
zones across five hits, two falls and recovery. In the main editor the
first observer was interrupted by a slow task and the second reached
its 110 s bound during the detour. With a longer observation window
ordinary Play continued through X 320.64, with the globe and all eight
films present, the four lower shafts measuring 7.5/5 cm, and Manny back
at 1000 HP after a lethal head hit. The full wall run was isolated.

## Socket film and visible shaft (UE 5.9)

Play and stands **5–9** use `GaitDrive::Track` to attach the effect to the
road body and each temporary stand body independently. Use **4** to see
the upper limbs deploy, brace and retract; **C** switches the camera.
The effect is generated at runtime. It requires the `BeholderGaitMath`
plugin and `/Game/BeholderPrototype/Materials/M_BeholderSocketFilm`.

`Leg7Skin` section 0 is the shaft: at scale 0.25 the visible diameter is
7.5 cm at the root, tapering over the first 25 cm to 5 cm. Section 1 is
the film: 15 rings of 36 sides, with a UV seam and a different vein
offset per socket. The cuff follows 30% of the current chain arc with a
0.15 s time constant. A shortening limit keeps it behind the returning
head. When the shaft disappears, the film remains around the seated eye.
`GaitFilm.cpp` updates it after pose commits, skipping settled poses.

`RuntimeDiameter` remains the input core (2.5 cm world diameter).
The surface gait uses the same `ShaftRadius` as the mesh for world and
peer sweeps, sampled self separation and active section sensors. Each
link uses the wider end of its taper. During a sweep the sum of minimum
preceding link lengths bounds the arc from below even during retraction.
The older joined lift, live foot and shell correction paths conservatively
bound tracked shafts by the root radius. Only the shaft is load-bearing;
the elastic socket film remains cosmetic and can flex through geometry.
The material source is
`tools/shaders/beholder_socket_film.hlsl`; the create-only material builder
and rendered gait check in `tools/native-staging` require a `StrideParity`
host. The builder must not overwrite an existing asset.

`filmA` (2026-12-21): 512 arch transitions and 6 load cases passed.
Rendered stand 8 crossed 360 cm in the isolated copy, then all four
upper shafts disappeared and the four films returned to their seats.
Main Play confirmed both diameters on all eight moving limbs on stand 8
through 30.24 cm. The placed start at (1360, 320, 104.998) still reported
−4 on the ordinary route as before installation. Local captures and
reports: `Saved/Film_film71f1dca4283a4e48835778dea0e73f02/`.

## Starting away from the original markers (v43e, UE 5.9)

The v43e Play start was **(8430, 320, 1414.997904)**. That level had
19 spheres. Older fixtures assuming 18 spheres, X2660, X3200 or X8400
require their historical staging layout. The description below v43 of
the v42 start and its performance numbers belongs to that earlier build.

`GaitStart.inl` works in world centimetres. The four lower sockets first
probe their nominal footprint, then search inward and to either side if
a corner misses. A horizontal normal alone does not identify a flat site:
the rim probes distinguish a road from a crown or thin rail. The latter
uses the contour fitter with individual digit contacts and tangent margins.

Deployment and alignment are separate. A placement-only request still
ends at the authored body transform. On the first ordinary navigation
request the desired shell centre is 105 cm above the mean of the four
measured contact centroids. A vertical phase bends the planted chains
without moving their world contacts. It must pass the load, joint and
swept-world checks before playback. Explicit surface commands have their
own destination frame.

On irregular starts or a refused ground window, the local search tries
shorter steps, lateral shifts and a narrower footprint. Each proposal must
make progress toward the goal; each leg gets its own height and contact
fit. This is bounded recovery from a stationary support set, not permission
to redirect a committed swing or skip checks for live changes. The HUD
lists physical driver slots, including both legs of a paired transfer.
The ordinary cycle reserves 2% angular headroom by stretching the clock
and repeating the preview. The live turn limit is unchanged. A sealed
route is still a refusal. A recovery from flat ground cannot initiate a
grade whose exit was rejected by the terrain planner.

### Verification

`Saved/Start43_512e1450d3f64edea5641b3c929932fa/` contains the installed
sources, previous and current DLLs, nine-actor save receipt, and results.
The v43e isolated 20 Hz observer (`tools/native-staging/check_gait_start.py`)
passed 13 cases: high, low, level, 10° incline, cylinders, steps, platform
edge, spheres, missing ground, sealed wall, narrow obstacle, long and edited.
The five irregular starts were followed for 55 cm or more, not the full
length of the surfaces. The narrow obstacle required a reduced stance and
side step; the observer followed 54 swings through X17305.57. The high
start (+50 cm, historical course) and reconstructed 19-sphere layout
(level start) reached X15100.12 in 351 and 350 observed swings. A previous
X14780 log warning alone did not establish a terminal failure.

Arch 512/load 6, eight guard and detour cases including `bank` and
`sealed`, and stands 5–9 at 12 Hz passed on v43e. The two guards had
failed on v43b because local recovery bypassed the refusal of a complete
route. The guard runner's postprocessing name collision was resolved by
checking the eight completed receipts separately. Ordinary installed PIE
`Start43_main_c3addb8b34c645718d3cc0051f4b0053` matched the 19 level-start
swings through X8652.47, 810 loaded digit observations, 2.10 mm minimum
sampled lid-to-plane clearance. No new rendered FPS benchmark.

## Variable supports and recovery (v42f, UE 5.9)

In v42f Play started on the road at X=2660. **5–9** selected the existing stands;
**C** switched the camera and **Backspace** returned to the road. The
new disturbances below are isolated PIE fixtures, not extra key bindings.
The standard editor settings and the saved level are not part of the update.

* **Support selection.** The ordinary gait uses three loaded tripods during
  transfer and four at rest. On a risky approach each upper socket probes
  its own ceiling lane, then an outward wall lane. One to four upper arms
  can join. On short gaps the planner tests a diagonal pair against the
  loss of each lower leg. `BeholderAssist` asks for all reachable reserve
  grips. Use `BeholderPierce=3` on the supporting collision components.
  When a lower bank is out of reach, free lower legs travel above the lip.
  The walker can hang entirely from the upper grips. It tests whether
  the floor alone can carry the shell before withdrawing them.
* **Paired moves.** A [six-foot exchange](#two-feet-at-once-in-a-six-foot-stance)
  can use two feet from the same row or different rows. With additional
  reserve, a lower and an upper foot may still move together.
  Both leave the force solve, both are swept, and both
  are excluded from the next beat. A failed paired trajectory can fall back
  to a single transfer during construction. `SwingSlots(Body)` returns
  the moving driver slots; `SurfaceContacts` retains its single primary
  slot for existing callers. Use `ClawContacts` for actual loaded tips.
* **Carrier motion.** Put `BeholderCarrier` on each kinematic collision
  component. During ordinary ground travel each foot, swing and landing
  moves in its own component frame. One deck carries the shell rigidly;
  separate decks move it by their mean displacement and change the limb
  shapes. Checks include stationary obstacles and relative deck sweeps.
  Use level tops, unchanged scale, up to 30°/s yaw, 6 cm/tick and 45 cm/s
  at the checked points, with mean acceleration at most 125 cm/s². These
  are rejection limits, not guaranteed operating speeds. Each foot needs
  to stay on its own deck through the cycle. This is kinematic support,
  not a Chaos simulation or a general rotating wall or ship controller.
* **Recovery.** Loss of up to four loaded tripods can trigger regripping
  or withdrawal under surviving grips. A separate vertical catch handles
  loss of all four lower contacts from a level stationary stance, with a
  coplanar terrace 3–15 cm below all twelve tips at gravity 980 cm/s².
  In flight `StanceValid` is false and no load is reported. Braking at
  0.6 g uses a stroke of depth/0.6. No safe catch means refusal.
  `PushGaitBody` accepts velocity changes of 1–90 cm/s subject to a
  checked recovery window, reach, load and collision limits. It does
  not accept pushes during carrier motion. A destination left above the
  new floor can still be unreachable after a successful catch.
* **Frame work.** Timed physical samples and contact boundaries are
  independent of mesh publication. Live checks run each tick, lookahead
  normally at most 60 Hz with immediate invalidation on traffic changes.
  Long terrain preflight uses a soft 2.4–2.5 ms slice at normal rates.
  Remote skin rings switch from 16 sides to 8 beyond 250 local diameters,
  back below 200. All 41 authored points and 40 sections remain. Use
  `tools\BeholderStands.cmd fast` for a separate 1280×720 window at
  80% internal screen percentage, without shadows or expensive effects.

### Isolated verification of v42f

`Matrix42_c12990f384224c2595c15bf917acc50f`, 20 Hz, untagged goals:
13 cases, 569 observed limb transfers including 129 simultaneous pairs.
The independent reviewer checked 103,539 loaded tip samples, friction,
grip limits, resultant force, torque and per-component slip. Largest mounted bone landmark
error: 0.00142 cm. All support counts from 3 through 8 were observed.

| Fixture | Observation |
| --- | --- |
| `mixed`, stand 8 | Floor, partial ceiling and side wall together; 21 paired moves. |
| `single`, `half`, `wall`, `triple`, `short` | Peak stance of 5, 6, 6, 7 and 6 feet respectively. |
| `chasm`, `collapse` | 370 cm break and removal of the entire near bank; hanging intervals, four feet on the far side at completion. |
| `impact`, `dual` | 60 cm/s lateral impulse, peak displacement 11.93 cm over a 1.887 s response; two lost rear tiles with slot 6 airborne. |
| `mixed`, `split`, stand 5 | 9 cm rise and 3° yaw; opposite movements of two decks (4 cm vertical separation, 2° relative yaw). |
| `drop`, stand 5 | Loss of one deck, fall 15 cm, 25 cm compression, recovery and 140 cm walk to the lower goal. |

To reproduce one case, use the isolated recorder instructions below,
set `cases=[5]`, `[8]` or `[9]` (`dual`), set `scope['layout']` to its
fixture name and insert `gait_adaptive_fixture.py` between
`gait_response_fixture.py` and `check_gait_stands.py`. Use a new output
path per run. The tests are sampled observations, not continuous
collision proofs or a guarantee for arbitrary terrain.

### Frame times on the road

On the same 467 swings from X=3200 to 7300, fixed 60 Hz NullRHI,
game-thread surface work fell from 15.41 s in v41e to 12.67 s in v42f
(−17.8% cumulative). Mean per active frame was 2.266 → 1.839 ms,
p95 4.169 → 3.007 ms and peak 14.424 → 12.414 ms. The measured skin
update averaged 0.104 → 0.062 ms. These are CPU costs, not rendered FPS.

Standalone UE 5.9 `-game`, RTX 4060, 1280×720 window, X=3200–7000,
451 swings per run. The other game was closed before these measurements.
The old v41e rendering profiles were taken under different system load;
their FPS difference cannot be attributed solely to the gait changes.

| Mode | Mean FPS | Worst rolling second | p95 / max frame (ms) | Frames over 16.67 ms |
| --- | ---: | ---: | ---: | ---: |
| Standard | 84.35 | 64.04 | 14.79 / 56.05 | 97 / 8,135 |
| `BeholderStands.cmd` | 91.91 | 68.78 | 13.53 / 53.73 | 39 / 8,788 |
| `BeholderStands.cmd fast` | 91.08 | 77.41 | 13.72 / 50.43 | 24 / 8,692 |

These windows exclude setup and late terrain. All three had individual
frames above budget. Their largest stalls near game time 61.1 s, and
further spikes near 122.2 s in the longer raw traces, coincide with
the engine's configured 61.1 s garbage collection interval.

In a separate lightweight run, the UE log confirmed incremental collection.
Enabling experimental incremental reachability and gather with 1 ms
targets reduced the longest frame to 29.16 ms, but 60 of 8,653 frames
exceeded budget, versus 39 of 8,788 on the ordinary lightweight run.
Mean / worst second: 90.49 / 67.48 FPS. The experiment was process-local;
the launcher uses the normal collector.

Use `python tools/profile_gait_frames.py Saved/GaitProfile_<id>.csv`
on the CSV from a real-time `-game -BeholderProfile` run. This summary
includes handoff frames as well as active gait frames. The default
window runs from the first X > 3200.01 to just before X ≥ 7000;
override with `--start` and `--end` for other road segments. The profile
flag exits the standalone process after 180 game seconds or demo completion.

### Regression archive

`Saved/Adaptive42_f2c53272e9ff4674bb1a1b7b5eca176d/` contains the source,
previous and installed DLLs, receipts and frame profiles. All five stands
passed at 3 and 12 Hz and the four v41 disturbances passed at 20 Hz.
The 76 historical route cases comprise 24 on v42d (traffic, random
obstacle changes, pace and curl) and 52 on v42f (guards, terrain,
deployment, rails, lost supports and two road starts). The v42f road
orders from X=3200 and X=8400 matched v41e for all 769 and 235 transfers.
The additional X=2660 run reached X=13660.11 with 813 matching transfers
at fixed 20 Hz. Arch parity passed 512 transitions and six load cases.

After installation, ordinary Play in the main UE 5.9 editor matched the
first 94 transfers from X=2660 to 3883.46, including the 55 cm step and
return to road height. `Adaptive42_main_79110194c56e45cfbd67886960007a98`
recorded 338 frames, 3,468 loaded claw observations and 2.10 mm minimum
sampled local plane clearance. PIE ended with no dirty packages.

## Autonomous gait and recovery (historical v41e, UE 5.9)

The saved `Beholder_Gait_Demo` now starts at **(2660, 180, 1414.997904)**.
Press **Play → T** for the road, **1–5** for the [interactive stands](#interactive-stands-v40f-ue-59),
**C** to switch cameras and **Backspace** to return. The X=3200 and X=8400
starts below are historical comparisons in isolated copies.

Use `RequestNavigate` as before. The ordinary road starts on four legs.
On a level approach the navigator inspects the leading foothold lanes up
to 168 cm ahead. Four consecutive missing samples 12 cm apart can trigger
an overhead search **without a goal tag**. Separate movable pieces with a
continuous walking surface no longer trigger that search on their own.
The braced planner fits the eight tripods independently. When the lower
footprint clears the hazard it can return to four-foot travel; release
requires a balanced lower stance. `BeholderAssist` allows assistance;
`BeholderReserve` is for explicit reserve tests.

For a raised target, the navigator looks for an endpoint with room for
the whole footprint. It compares the stand-off distances to the nominal
105 cm, samples nearby walls along the approach and searches both world
axes and oblique surface tangents. Reaching the target coordinates on
the wall no longer skips a remaining transition onto the ceiling. Use
the explicit face tag above for an ambiguous destination. The search is
local (40 cm cells, 384 expansions), and a route can be refused by the
actual swing and clearance checks.

* `PushGaitBody(Body, DeltaVelocity)` is a Blueprint-callable world-space
  velocity input in cm/s. During a checked gait window it tests a transient
  displacement `v*t*(1−t/T)^3` and its inertial load, compensating chain
  positions by arc length. False means the request was refused (e.g. above
  36 cm/s, insufficient recovery time, or unsafe support). Feed impulses
  from gameplay events; the shell is kinematic.
* Put `BeholderCarrier` on the **collision component** of a kinematic
  horizontal platform. All four tripods must be on the same component.
  During ordinary walking the support frame, swing and landing plan
  translate together. Rotation, scale changes, vertical motion, movement
  above 6 cm/tick or 45 cm/s, and acceleration above 125 cm/s² are refused.
  The world goal stays fixed. Start moving the deck after deployment.
* With upper reserve, loss of one or two loaded feet removes them from
  the force solve immediately. Recovery holds the shell, lands an
  already airborne foot first and tests replacement sites and both
  orderings. Continuing requires viable loads and a fully swept recovery.

Large terrain windows (at least eight transfers) expand Hermite segments
and solve their clocks on a private worker snapshot. World traces, command
validation, preflight and pose publication stay on the game thread. A
replacement runway that needs its first samples immediately remains
synchronous. The preflight slice is a soft budget, roughly 3.7 ms at
60 Hz. Cruise lean follows filtered acceleration; the free span also
has a phase-lagged lateral wave that vanishes at the mounts.

`tools/native-staging/gait_response_fixture.py` extends the isolated
`check_gait_stands.py` recorder. It clears the navigation tags, varies the
wall angle, moves the supporting deck, injects a push and removes two
tiles. `tools/review_gait_stands.py` checks support positions in deck
coordinates, force and moment, turn completion, return to the path,
both recovered tripods and the loaded bone landmarks.

### Isolated verification

UE 5.9 Win64 v41e passed the 512 arch transitions, six load cases, all
five normal stands at 12 and 3 Hz and the following four **untagged**
navigation trials at fixed 20 Hz (`Response41_3c6a111168ab4121993e99118c0e3aee`):

| Scenario | Swings | Observed outcome |
| --- | ---: | --- |
| Horizontal carrier | 20 | Moved the deck 6 cm out and back during a 140 cm walk. No loaded tip moved ≥0.001 cm relative to the deck between samples. |
| Floor → wall → ceiling → return | 56 | Wall yaw 8°, destination 80 cm higher, returned upright to the starting position. |
| Unsupported span and push | 56 | Across 90 cm with upper feet taking up to 59.66% of vertical load; +18 cm/s lateral impulse produced 1.62 cm displacement and rejoined over 0.862 s. |
| Two rear tiles lost with slot 6 airborne | 26 | Five loaded legs held the body. Slots 0 and 2 recovered 10 cm lower. Upper contribution peaked at 83.81%. |

The four recordings contain 54,543 loaded tip observations. Largest
sampled bone-landmark error was 0.00194 cm. Two additional randomized
gap/roof layouts passed, forced bracing without grip was refused and
a second missing tile with no replacement directly underneath was
recovered by reaching sideways. These cases use temporary PIE geometry.

To reproduce the perturbed cases in a disposable editor copy, load
`Lvl_ThirdPerson` with no active PIE and run the scripts below in one
Python namespace (use the absolute tools directory and a new output path).
Use `-NullRHI -UseFixedTimeStep -FPS=20 -NoBackgroundThrottling` on the
editor process. The recorder owns the PIE session and writes after teardown.

```python
from pathlib import Path
tools = Path(r"D:\Unreaall\Detectsystemp 5.9\tools")
scope = dict(cases=[7, 8, 9, 5], isolated=True, rotate_wall=8.,
             output=str(tools.parent / "Saved" / "ResponseReplay.json"))
for name in ("gait_response_fixture.py", "check_gait_stands.py"):
    file = tools / "native-staging" / name
    exec(compile(file.read_text(), str(file), "exec"), scope)
```

Review the output with `python tools/review_gait_stands.py Saved/ResponseReplay.json`.

The X=3200 and X=8400 road runs matched all 769 and 235 swings respectively
against v40f. At 20 Hz, X=3200–13660 took 447.80 vs 441.95 game seconds;
the X=8520–13140 interval took 222.40 seconds on both. Across the v41
series the 76 route cases comprise v41c (26 terrain/guard, 16 traffic),
v41d (three shifted and three lost/redirected support cases) and v41e
(six starts, five pace/curl, 15 field/rail, two roads).

### Installed start and frame times

The additional isolated run from X=2660 reached X=13660.11 in 813 swings.
At 8 Hz the observer caught only six tips above the narrow hurdle; at 20 Hz
it observed all twelve, with 5.63 cm minimum sampled clearance. After
saving only the placed body's external actor package and loading v41e, the
main editor run `Response41_main_710649461d974827b033d1ae5aff85c4` matched
the first 94 swings through X=3883.46. All twelve tips reached the 55 cm
block and returned to road height. Across 338 samples the minimum local
plane gap was 2.10 mm. The full route was checked in the isolated copy.

| Matched route / measure | v40f | v41e |
| --- | ---: | ---: |
| Fixed 60 Hz NullRHI, 467 swings: peak surface work on game thread | 90.46 ms | 14.42 ms |
| Same, p95 / p99 | 3.61 / 10.04 ms | 4.17 / 6.12 ms |
| Same, cumulative surface work on game thread | 15.84 s | 15.41 s |
| 720p standard, 451 swings: mean / worst second | 44.3 / 12.9 FPS | 31.9 / 27.2 FPS |
| 720p lightweight, 451 swings: mean / worst second | 78.8 / 34.6 FPS | 75.8 / 35.2 FPS |
| Lightweight frames over 16.67 ms | 648 / 7255 | 511 / 7131 |

The CPU window was X=3200–7300; rendered runs covered X=3200–7000.
The timer excludes worker time. The largest game-thread gait spikes fell,
but rendered averages were lower in these runs. The v41e lightweight
frame p95 was 17.62 ms and the maximum was 68.03 ms; **60 FPS was not
sustained**. Archive: `Saved/Response41_dc8202e7c0804a1990474d89b9d82d96/`.

## Interactive stands (v40f, UE 5.9)

Start **Play** on `/Game/ThirdPerson/Lvl_ThirdPerson` and focus the game
viewport. The placed demo stays on the arena. In standalone
PIE the top number row selects a temporary stand. Pressing the same
number again starts a fresh run. The platforms for these numbered
stands exist only during Play.

| Key | Demonstration |
| --- | --- |
| 1 | 20 m straight, defaults to pace 4. Try Ctrl+1–5 or Ctrl+0 (auto). The bottom readout shows measured speed. |
| 2 | Three raised pads with alternating edges, 8.4 m of travel. |
| 3 | Floor → wall → ceiling → wall → floor. Watch the shell rise 80 cm and the working sockets change. Set Max Step Angle to 90° for the original inversion. |
| 4 | A 6.1 m gap. Grip the beam, walk on the ceiling alone, replant on the far deck and release the beam. |
| 5 | A rear plate drops. Look for 12 loaded tips, then 9 while the displaced foot reaches a deck 10 cm lower, then 12 again. |
| C | Switch between tracking and the free spectator at the stand. |
| Backspace | Remove the temporary stand and restore the arena view and HUD. |

`beholder.Stand 5` through `beholder.Stand 9` and `beholder.Stand 0`
are console equivalents for selecting and closing these stands. See the
[full key map](#play-controls). The upper HUD counts loaded tips; it reports
game-frame cadence, which may be throttled in a background editor.

For a lighter standalone run, double-click `tools/BeholderStands.cmd`
on the UE 5.9 workstation. It launches the same level in a 1280×720
window. It uses FXAA and simpler shadows and disables dynamic GI,
reflections, motion blur, volumetric fog and clouds for this process.
Lighting and shadows will differ from normal Play. The two legacy 5.6
plugins are excluded for this launch, as in the installed editor session.

`GaitStands` spawns a separate instance of the placed body and navigator
classes, uses the ordinary socket deployment code and calls `RequestNavigate`.
The `BeholderSurface` target changes its orientation and position only
after navigation has finished on the ceiling. In a corner, the shell
rotates through the airborne phase while planted tripods keep their
world transforms. On a wall the reach also carries part of the translation.

`BeholderAssist` permits assisted horizontal travel from a deployed
stance. Upper holds need material with positive `BeholderPierce` capacity
at the selected reach sites. `GaitBracing.inl` probes real footholds;
it has no stand coordinates. The internal order is lower 0/2/4/6 then
upper 1/3/5/7. `ClawContacts` reports actual socket indices, with three
forces per loaded foot. During braced travel the load solver includes
planned linear acceleration. It checks force, moment and digit capacity
again before accepting a stance. Retraction starts only after a check
that the four lower feet alone can support the shell.

With reserve already deployed, the planner removes the lost reactions,
holds the shell, finishes an airborne landing if necessary and searches
around the lost patches for replacements. All repair transitions must
pass preflight. With insufficient reserve or no reachable replacement,
the motion stops. Ordinary four-foot walking
still refuses to balance on just two feet. These are kinematic and
load-feasibility checks, not a rigid-body fall simulation.

The native commit reuses self, peer and turn checks for immutable,
preflighted sample pairs. It still checks the current world, commands,
mounts and contact patches. Within one uninterrupted batch only, an
unchanged limb can reuse the previous sweep's endpoint. Other limbs use
grouped bounds and midpoint capsules. The rollback arrays are accessed
through per-pass descriptors. Skin rings share a 16-angle table; moving
the body alone does not rebuild a fully folded upper limb.

### Verification, 21 December 2026

Archive: `Saved/Brace40_f6c77f49ea2e4b33b2015ecc5e4739dc/`. The installed
editor ran the placed route from X=8400 to X=13660.13 (235 swings matching
the isolated run), then all five stands with the road demo running.
`tools/review_gait_stands.py` checked 21,000 loaded tip observations,
tripod immobility, reaction sums, moments and the return to 12 lower
contacts. Maximum sampled bone-landmark error was 0.00169 cm or less.
The swing counts (168/76/56/56/25) and order matched isolated 12 Hz PIE.
The five stands also passed at 3 Hz. Enhanced Input simulated 5–9,
restarting a stand, toggling C twice and Backspace during a run; the
original spectator location was restored. See `Keys40_*.json`.

On stand 8 the upper tripods supplied up to 59.6% of body weight in
vertical reaction. On stand 9 slot 0 lost its tile during slot 6's
swing. Six legs held the shell until slot 6 landed; slot 0 then planted
10 cm lower. Two altered gap/roof layouts passed. Removing the roof grip
prevented travel, and a second lost foot stopped the body in place.

The archive includes 512 arch transitions and six load cases. Of 76
isolated route cases, 74 ran on v40e; only `GaitStands.cpp` changed for
v40f (lighting, backdrop and camera). Both placed route lengths and the
stand checks ran on v40f. At fixed 20 Hz the complete X=3200–13660 road
kept the v39f order of 769 swings, took 443.95 → 441.95 game seconds and
spent 36.40 → 34.25 s below 5 cm/s across the three terrain segments.

On the i5-12400F / RTX 4060, fixed 60 Hz NullRHI, the same 467 transfers
at X=3200–7300 took 20.22 → 15.84 s of cumulative surface CPU time.
Paired 720p standalone runs at X=3200–7000 averaged 36.0 → 44.3 FPS,
with surface work 5.04 → 4.20 ms/frame. Performance varied: an earlier
v40f run averaged 25.0 FPS; one concurrent editor capture exceeded the
video memory budget. With the lighter launcher settings the isolated
road averaged 78.8 FPS (648/7255 frames over 16.67 ms). The first 44.23 s
of an isolated run with stand 8 active averaged 72.0 FPS (132/3184 over
budget). These are averages, not a sustained 60 FPS guarantee.

## Terrain motion and load transfer (v39f, UE 5.9)

`Synchronize` and `Scattered` reduce lateral reversals inside the measured
support bands. `Retiming` varies the local clock with body speed, filters
short changes and rechecks the resulting accelerations and reactions.
`FrameBudget` spreads the approach to a mandatory airborne or contact
pose over adjacent ticks. Recovery on grades can take up to 0.46 s.
The free head turns as a unit during the first 75% of horizontal travel;
curl and reopening follow that turn phase, including before a long descent.

`GripRisk` ranks the worst digit's friction usage under nominal vertical
load. Pipe ordering compares the improvement from moving either foot.
The scattered search weights the three remaining tripods by their
estimated load shares. `Distribute` projects the four-foot handoff onto
the feasible reaction interval. Actual per-digit pressure, friction,
resultant and moment checks apply throughout the motion.

Matched fixed 20 Hz PIE, v38c → v39f, X=3200–13660: 468.30 → 443.95
game seconds, 769 swings each. X=8520–13140 took 246.55 → 224.55 s.
Across the three complete terrain segments (174 swings), time below
5 cm/s fell from 53.30 to 36.40 s. Mean vertical reaction at first
contact fell from 15.8% to 4.5% of body weight; immediately before
liftoff it fell from 15.4% to 4.1%.

| Segment | Mean frame jerk (cm/s³) | p95 tilt rate (°/s) | Mean ready before contact (s) |
| --- | ---: | ---: | ---: |
| Ascent | 3190 → 1428 | 27.5 → 21.2 | 0.163 → 0.235 |
| Pipes | 3084 → 1560 | 24.3 → 19.1 | 0.168 → 0.233 |
| Scattered supports and descent | 4755 → 2298 | 18.6 → 17.7 | 0.208 → 0.358 |

`terrain_dynamics` differences published body positions three times at
the same fixed cadence. Differencing the planner's sampled inertial
acceleration instead gives 514 → 686, 479 → 638 and 1502 → 1420 cm/s³
respectively. Readiness requires unchanged angles and all three world
tip offsets relative to the head through contact (0.001° and 0.01 cm).
The minimum observed lead across all three segments was 0.10 s.

512 arch transitions, six loads and 70 isolated PIE cases passed,
including perturbed spheres and rails, removal of loaded and future
supports, four paces and moving obstacles. Main PIE
`Glide39_main_6fb5f55db7004c14af442f18f295fe26` matched all 235 swings
from X=8400 to 13660.13. Slot 4 averaged 61.46° on paired pipes.
Archive: `Saved/Glide39_68b619e3f06c427fa9a782c35b6a33f3/summary.json`.

## Pipe grip by foot (v38c, UE 5.9)

On the paired pipes v37c averaged 53.9° but slot 4 averaged only 37.3°
over seven landings. `FitGround` now samples the neighbouring normals
for evidence of curvature around a shared axis. On such patches it adds
±45° and ±60° to the whole-mount search, including inventory probes.
`Traverse` caches the higher required mount position of both sockets
using each track. A penalty for lift beyond the first coarse open band
discourages wide tracks too far down a pipe flank. Contact, load, clearance
and flight checks still apply to the actual placement.

The reviewer reports `headFit.paired.bySlot` and `headFit.single.bySlot`.
In ordinary Play the paired-pipe means were 61.39°, 61.56°, 61.46° and
61.69° (slots 0, 2, 4, 6); slot 4's least-open digit improved from 35.55°
to 56.95°. Its mean centre distance to the nominal barrel fell from
14.13 to 6.89 cm. All four averaged 64.34° on the single cylinder.

512 arch transitions, six loads and 14 isolated PIE cases passed:
X=8400, nine cylinder cases, three perturbed courses and X=3200 at
20 Hz. On shifted pipes the four means were 61.1–61.3°. The full route
took 468.30 game seconds vs 466.55 for v37c, both 769 swings. Main PIE
`Barrel38_main_c0c35e62a9c54dc285dd813e91ce1023` matched all 235 swings
from X=8400 through X=13660.13. Archive:
`Saved/Barrel38_8b2631ff896a406fbc3cfb48a0b1b565/summary.json`.

## Close, wide footholds (v37, UE 5.9)

`FPlan::FitGround` starts at the enclosing eyelid sweep, reserving 0.2
world cm plus 0.01 cm of numerical clearance. On an unobstructed plane
at demo scale this puts the head centre 6.96 cm above the surface.
Requiring contact fixes the three opening angles at about 68.7° there:
opening to the mechanical limit of 90° would lift the tips off the floor.

For a curved or restricted landing the solver tries the original mount
heading and turns of ±15° and ±30° around its axis. It brackets the first
feasible height band, then bisects it up to five times (0.05 cm stopping
width). It also tries the measured tripod tilt. Candidates are ranked by
height along the probe normal, then by the average of the smallest and
mean opening angles. This is a bounded local search; a lower isolated
band or a better heading between samples can be missed. The inventory
probe can stop at feasibility; actual landings go through the full fit.

Each claw still rotates in its own calibrated plane. Its rigid hull may
hit on a vertex, edge or face. The loadable-normal limits apply at the
solved contact, rather than to transient points in the angle solve. Four
additional probes per digit, 0.6 cm away in the local tangent plane,
reject marginal support near a lip. These samples do not prove a solid
disk. The flight checks cover the contoured end of a transfer in either
direction, and the terrain clock includes end-link spin as well as bend.

On a convex tripod the reactions can brace in opposite directions along
each chord, according to the difference in measured normals. Each pair
adds zero resultant and zero moment. The solver checks compression and
friction for each resulting force, falling back to equal thirds only if
those also pass. `ClawContacts` reports the same split used in planning.
The contact positions and angles remain fixed throughout loading.

`tools/review_beholder_surface.py` checks the three forces and their
moment about the foot centroid. Its `headFit` statistics count a newly
loaded tripod once, excluding mixed seams. Areas are measured on the
three world contact points. Distances are from the **centre** to the
finite box or nominal smooth cylinder/sphere. They are not eyelid gaps:
the collision meshes are faceted, and the independent sphere overlap
check is authoritative for sampled clearance.

### Comparison from X=8400 (fixed 8 Hz, isolated PIE)

Same actor pose and course. Mean values per loaded tripod, v36a → v37c.

| Surface | Placements | Opening (°) | Centre distance (cm) | Triangle area (cm²) |
| --- | ---: | ---: | ---: | ---: |
| Ramp / deck | 44 / 38 | 68.7 → 68.7 | 6.96 → 6.96 | 413 → 413 |
| Single cylinder | 24 | 27.8 → 64.4 | 16.39 → 6.79 | 104 → 387 |
| Paired cylinders | 24 | 24.9 → 53.9 | 16.77 → 9.18 | 85 → 307 |
| Spheres | 18 | 22.1 → 53.0 | 16.83 → 7.74 | 69 → 303 |
| Rails | 12 | 25.9 → 42.1 | 17.06 → 13.86 | 97 → 220 |

Both runs reached X=13660.13 after 235 swings. X=11095–13140 took
79.50 → 77.75 game seconds. The intermediate v37b clock with equal
reactions took 93.00 s. v37c used 13 spheres; the minimum rail side
margin was 0.601 cm, down from 3.883 cm with the compact grip. The
minimum inferred coplanar lid gap was 0.210 cm. All 2,158 sampled
frames passed the lid overlap guard; 22,971 loaded claw observations
included 8,625 with a force different from one third of the foot load.
The route exercised tip contacts; it did not independently demonstrate
an edge- or face-only grip.

### Verification and installation (v37c)

UE 5.9 Win64: 512 arch transitions and six load cases passed, followed
by 34 isolated PIE cases (the two placed starts, six deployment cases,
nine cylinder and six grade/rail cases, three perturbed courses, three
focused crossing/loss cases and five pace/curl runs). The three perturbed
courses changed all 18 spheres; one also varied both rails. All reached
X=13660.11 with at least 0.601 cm sampled lateral rail margin. Removing
the future sphere at (11850,430,1610), 537.68 cm ahead, produced 37
replacement transfers and zero contacts there versus 261 in the reference.
Loss of a loaded sphere held the body, heads and 328 chain points.

The fixed 20 Hz X=3200–13660 comparison against v35j took 466.55 s
versus 471.90 s, with 769 swings and 97,293 loaded claw checks in v37c.
The X=11095–13140 window took 77.65 s versus 79.55 s. All 42 last
airborne samples there already had their touchdown angles. These are
game times, not rendered frame rates.

After installing the native plugin, ordinary Play in `Lvl_ThirdPerson`
from the saved X=8400 matched the 235-swing sequence and the table above
through X=13660.13. `Spread37_main_d1eb9c35dd5841b4b33425bcb45af034`
recorded 13,446 loaded claw checks and 1,264 overlap checks. PIE ended
with no dirty packages. Archive and source hashes:
`Saved/Spread37_f82dd5aef8d44ee0bc880e3f5dd51cb4/summary.json`.

## Automatic starting contacts (v36, UE 5.9)

Move `Beholder_Gait_Demo` to the desired start on level ground before
Play. Only the body needs to move. The four `Beholder_Gait_Goal*`
actors are historical placement aids. `AdvanceGaitDeployment` retains
its `Goals` pin for Blueprint compatibility but does not read the array.
The navigation destination is still a separate actor.

`FPlan::Deploy` reconstructs the original footprint at each folded lower
socket (0/2/4/6): 460 local cm along its X axis plus the closed claw tip
offset. It probes down from socket height at that XY, bounded by the
scaled chain length plus the tip. This tracks translation, yaw and the
measured floor height. The initial stance still requires near-level
ground, three valid claw contacts per foot and a balanced body. The
120-sample extension is preflighted before motion; execution rechecks
the actual body, sockets and supporting collision patches. A missing
floor does not trigger a fallback to the old markers.

Verified v36a on UE 5.9 with the old markers still centred at X=3200.
The isolated X=8400 start reached X=13660.13 after 235 swings. Four
additional starts (original, yaw 37°, raised 25 cm, empty Goals) landed
on 12 claws with matching horizontal footprints in body heading space.
Missing ground refused before extension; removing it at cursor 66 held
the last pose. The placed host alone was saved at (8400,180,1414.997904).
After restart, ordinary Play reached X=8652.28 (23 swings, 915 loaded
claw observations) before the observer stopped PIE. Receipts:
`Saved/Auto36_4d4e101024554ec5a121e33c43a9a08b`.

## Carrying the body across scattered supports (v35, UE 5.9)

`GaitScatter::Search` compares complete routes through the first finish
layer and the next two layers. The score combines an estimate of foot
travel and body transfer time with the stance cost (including reach and
width of the feasible support band). These are search estimates. The
actual schedule depends on joint motion and admissible reactions.

`FPlan::Scattered` computes the entry and exit of a swing separately.
Before lift-off the moving foot must reach the old contact; at touchdown
it must reach the new one. The other three feet must reach both poses.
The body can carry part of a lateral shift through the swing when both
the tripod and the corresponding four-foot stance have room. Drops over
78 cm use a shorter symmetric advance: an earlier asymmetric descent
failed the leg sweep at a rail edge. The full interpolated path still
has to pass the load and collision checks.

`Retiming` varies the clock ramp with body speed. After finding a stable
clock, it tries to recover speed up to the turn limits on scattered
routes above walking pace. Alternating forward and backward passes try
to match the adjacent velocities, then bisect between feasible and
proposed rates. A full pass without changes is required before replacing
the stable clock. Every interior sample must pass `Balance` and the
240 cm/s² limit here. The limit applies to the terrain clock, not to all
other locomotion modes. Lean, curl, opening before touchdown and the
final collision checks run against the selected timings.

### Loss of a future support

`ReplaceCrossing` first rechecks all loaded feet and the target. On a
fully preflighted crossing it can retain up to four more landings before
the missing support. It looks for a slow level four-foot stance, scans
again on the original lateral and longitudinal grid, and plans from
that stance with the previous foot recorded. If the central probes give
no route, short patches get additional probes 8 cm off centre. Search
remains bounded and can refuse a geometrically possible route.

The splice works backwards from a stop, lengthening intervals only
where necessary, checking loads on the approach and on departure from
rest. `CheckedRunway` limits execution to the verified prefix until the
entire new suffix passes preflight. The live sweep still covers each
intervening pose. Already vacated sites stop participating in the future
support check; occupied sites remain live guards. Loss of a loaded
support or a second loss during an incomplete preflight stops the command.

### Planning cost

Phase samples use a common immutable entry pose. Workers build distinct
samples, calculate turn limits and evaluate independent inertial loads.
Unchanged adjacent durations reuse the previous load result within one
retiming call. World queries and pose publication stay on the game thread.
The chain self-test uses the lowest remaining projection to skip separated
links even with a folded tip. A world overlap of the whole limb now checks
four ten-link bounds and a separate eye bound before exact capsule tests.

### Focused verification (v35j)

At fixed 8 Hz from X=8310, `Focus34_placed_ca5d7e6c705549f29359c229e0f9d664`
reached X=13660.11 after 244 swings. The X=11095–13140 window took
81.25 game seconds versus 137.00 for v34k (1.69×). `swing_motion`
counts intervals with the same airborne foot at both ends. On the
scattered crossing the time below 1 cm/s fell from 30.25 to 9.00 s
out of 65.375 and 29.625 s of such intervals, respectively. No sampled
interval here had a stationary body or negative X displacement.

In `redirectB35_placed_141401e205884891b153b58b3c896ee4` the observer
disabled collision on the sphere at (11710,500,1610) during the swing
of slot 2, 405.84 cm ahead of the body. The unchanged run had 105
loaded claw observations on it; the modified run had zero. The planner
detected missing landing index 12 at cursor 1595, retained the prefix
through 2841 and built 37 replacement transfers. The window took 81.75 s.
The run reached the same exit after 245 swings with 23,988 loaded claw
checks. The two runs used 14 spheres each. The observer disabled collision
only in the PIE world; the reference actor and map stayed on disk.

Removing (11860,260,1610) instead exhausted both searches. The body
stopped at X=11304.16 with the three remaining feet loaded. Removing
that sphere one frame after the successful replacement above stopped
the new plan at X=11306.64, still within the verified prefix. Removing
an already loaded sphere during the swing of slot 4 at X=11408.78
invalidated the stance. All three refusals held the body, lower heads
and all 328 chain points at the last observed pose.

`tools/native-staging/scatter_variants.py` varies each of the 18 PIE
spheres independently within ±5/8/3 cm on X/Y/Z and ±5% in uniform
scale. Seeds 19, 41 and 73 each reached X=13660.11 in 244 swings using
14 spheres. The scattered window took 80.875, 80.750 and 80.625 s.
The separate grouped shift moved 13 spheres and used 10 of those.
The combined test `rails4135_placed_6ad9832010a24036ae72f72c03101c01`
also moved both descent rails independently and changed their width
and length. The first search ran out of moves at depth 34. With the
additional off-centre probes it found 11 finishes and selected a
46-transfer crossing. The run reached X=13660.11 with a minimum
observed rail margin of 3.53 cm. This fallback is expensive: the
interval from search exhaustion to comparison was 1.32 s of wall time
in this isolated run.

### Full route at fixed 20 Hz

`Dense34_placed_5bf482b3ae4844d19ac89b370ccb0d73` is the v35j trace
(the observer prefix is shared with v34). Against the v34k 20 Hz run,
X=3200–13660 fell from 528.10 to 471.90 game seconds, and X=11095–13140
from 135.70 to 79.55 s (1.71×). In the latter crossing the torso travelled
891.2 cm during same-foot airborne intervals versus 493.2 cm previously.
Time below 1 cm/s during these intervals fell from 30.10 to 9.75 s.
All 42 swings had the landing angles on the last observed airborne
sample. Each loaded stance had 12 claw contacts, or 9 during a swing.

The full trace contains 769 swings, 9,439 samples and 98,553 loaded
claw observations. The minimum observed rail margin was 3.87 cm, the
hurdle tip gap 5.63 cm and the local coplanar lid gap 2.10 mm. Maximum
landmark error was 0.00284 cm. Maximum socket-to-eye reach on the
scattered section was 237.38 cm (rounded up). Its sampled acceleration
peaked at 239.98 cm/s² (rounded up). The section used 13 spheres and did
not require non-apex contacts. These are sampled measurements, not GPU
frame timings or a guarantee on arbitrary geometry.

At fixed 8 Hz `Crown34_placed_d3f055311c5b47d3a30f9272de36f870`
matched the 20 Hz order of all 769 swings and the final body position.
Against v34k at 8 Hz the same crossing took 79.50 versus 135.75 s
(1.71×); X=3200–13660 took 572.625 versus 629.000 s.

### Frame profiling and installation

The two UE 5.9 builds ran sequentially with `-game -BeholderProfile`
in isolated copies. Rendered window: 1280×720, D3D12, RTX 4060,
active gait at X=3200.01–7000. Each figure is from one run per build.

| Metric | v34k | v35j |
| --- | ---: | ---: |
| Mean FPS | 22.73 | 22.68 |
| Frame time p95 (ms) | 49.21 | 49.45 |
| Longest frame (ms) | 344.53 | 179.78 |
| Mean `surface_ms` | 4.17 | 4.21 |
| Maximum `surface_ms` | 331.65 | 165.39 |

Mean rendered throughput was essentially flat. All 2,602 measured
v35j frames exceeded 16.67 ms. The render profile ends before the
spheres. Separately, fixed 60 Hz `-NullRHI` at X=3200–7300 matched
6,658 active frames and 467 swings. Total measured surface-gait time
fell from 18.363 to 17.948 s (−2.26%). This is CPU-side elapsed time,
not a rendered frame rate.

The validated DLL passed 512 arch transitions, six load cases, 61
isolated scenarios, eight paired lean scenarios, fast at 30 Hz and
`rush` at 45 Hz, plus the focused variants above. In the 80 Hz traffic
suite automatic pace crossed 1.425 s before the obstacle in `window`
and manual pace 3 crossed 1.538 s after it in `manual`. Walking lean
continued after all 24 measured touchdowns.

After a clean restart the main editor loaded the identical DLL.
`Stride35_main_34bbd94762bd42d796a6c9d033d5eb08` matched all 244
focused swings from X=8310 to 13660.11, with 13,899 loaded claw checks.
The crossing took 109.34 game seconds in this variable-rate editor run.
The observer stopped the active command at the test boundary, before
the distant goal. PIE ended with no dirty packages. See
`Saved/Stride35_5bf482b3ae4844d19ac89b370ccb0d73` for the archive.

## Scattered supports and local timing (v34, UE 5.9)

When the two tracks end and no new cross-section fits, `Traverse` can
switch to `Scattered`. The scan runs in the travel frame. It groups
ray hits by component, probes compact high points and long strips, and
looks for a level exit with room to resume the normal stance. Bounds
seed the probes; the planner does not look up actor labels or waypoints
on the obstacle course. Each proposed foot has its own fitted head,
three measured claw patches and a socket-relative reach check.

`GaitScatter::Search` retains up to 192 states per layer, for at most
112 transfers. A state records the four occupied sites, the last foot
and the body pose. `Corridor` intersects the three-foot support region
with the quadrangles before and after landing. It includes the old and
new eye positions in the reach estimate. A long downward transfer can
turn a forward socket toward the landing, crouch, then raise the shell
for an eye passing underneath. Extra forward travel during a swing is
limited by the measured support interval and the neighbouring steps.
On this route `Arch` resamples the curve by arc length, reducing bow
near full extension and turning outwards in a tight fold. The socket,
terminal link, 41 points and individual link limits still apply.

For contoured contacts each of the three calibrated tetrahedra is swept
as a convex shape. The contact is projected onto the moving claw, then
probed on the actual support component. The angle correction uses that
material point's orbital displacement. A separate refinement rotates the
whole head toward the measured contact plane if it reduces the spread of
the three angles. This preserves the three radial planes. The verifier can
reconstruct a non-apex contact from all four bone-local vertices.

`Retiming` limits the local clock by the peak turn of adjacent links.
Backward and forward passes spread braking and acceleration. A failed
load or acceleration check reduces the rate on both sides of that sample;
the planner then recomputes accelerations and checks loads again. The
result still goes through lean preflight and live sweeps. A search hit
alone never authorizes a step.

The scatter scan is bounded to 23.5 m forward and 2.4 m on each side.
It targets stationary supports with a visible upper surface and a level
exit. It can miss small patches, disconnected regions of one component
or a route requiring backtracking. The beam search is not exhaustive.

### Fixed-step comparison

Two isolated `-NullRHI -UseFixedTimeStep -FPS=8` runs on the same
saved course, including the same 18 spheres, gave the following elapsed
game seconds between the first observations at each X coordinate:

| Window (cm) | v33c | v34k | Speed ratio |
| --- | ---: | ---: | ---: |
| 3200–11095 | 808.125 | 476.500 | 1.70 |
| 6850–8100 | 155.500 | 80.750 | 1.93 |
| 8580–9730 | 141.625 | 70.250 | 2.02 |
| 10275–11090 | 153.875 | 64.625 | 2.38 |
| 11095–13140 | stopped | 135.750 | — |
| 3200–13660 | stopped | 629.000 | — |

`Baseline34_placed_f0d88d00cc104a0eba5b4606084d3121` reproduced the
v33c refusal at X=11098.51. `Crown34_placed_8f8498377ba4425ea78e02d94ff060ff`
reached X=13660.11 with the command still active. At the last cylinder
stance the largest within-foot difference between claw angles fell from
13.19° to 0.24°. Across the scattered section this start used 13 sphere
components and 41 transfers; the approach starting at X=8310 used 14 and
42. The 8 Hz timing trace can skip the instant a toe crosses the thin
hurdle, so the denser trace below checks contact coverage. These measurements are
travel times, not rendered FPS.

`Dense34_placed_a874284ad33745039db9776edb2c2d11` at fixed 20 Hz
captured all 12 tips above the hurdle (minimum observed gap 5.63 cm).
The order of all 768 swings and the last body position matched the 8 Hz
run. The independent review checked 109,842 loaded claw observations in
10,563 samples. Minimum observed rail margin was 3.87 cm, the local
coplanar lid gap 2.10 mm and maximum contact error 0.00284 cm. The
scattered section reached 237.37 cm between socket and head. Total
elapsed time at 20 Hz was 528.10 game seconds; publication barriers at
low tick rates affect elapsed time, so use the matched 8 Hz runs for
the speed comparison.

The focused comparison starts at X=8310 in PIE. The normal and shifted
variants reached X=13660.11 in 243 transfers. In the shifted run, 13
spheres moved by (+3, +9 or −6, +2) cm before planning and 10 of the
moved spheres received contacts. In a separate
loss test, disabling a loaded sphere during the swing of foot 4 produced
result −4 at X=11414.46. The body pose, lower heads and 328 chain points
held at the injection sample. The stance was invalidated.

Separate isolated PIE instrumentation called the same convex sweep against
a transient sphere. All 27 combinations (three claws × 26°, 54°, 71° ×
apex, edge midpoint, face centroid) struck the expected component within
0.000008 cm of the intended material point. This tests the rigid feature
query. The 8 Hz course trace did not require a non-apex contact.

### Timing a moving crossing

The v34i `rush` fixture exposed a mismatch between planned link time and
published poses. At X=3492 the body could wait clear of the crossing, but
its front feet were already in the lane at X≈3597. The obstacle caught up
and the command failed. A cycle must publish at least three poses per foot
(curl, spread and touchdown), so the planner now checks a second arrival
estimate using twelve measured frame intervals per cycle. `FTraffic`
tracks this interval once per world observation. Before moving from a
safe stance into one that cannot wait, `TimedCruise` checks the actual
stride length and duration, allowing 80 ms for dispatch. The
nominal check still applies; the slower estimate cannot turn a detected
collision into permission to move. This is a local prediction, not a
guarantee against a sudden reversal or an arbitrary frame stall. Scaling
the entire travel clock a second time double-counted joint limits already
included in the entry speed in v34j. It made the automatic runner miss
the tested gap. The new estimate instead caps the sustained cruise speed.

v34k passed the 15 crossing scenarios at fixed 80 Hz. With the same
obstacle starting 520 cm ahead, the automatic gait accelerated and crossed
1.41 s before the obstacle centre (`window`); manual pace 3 slowed and
crossed 1.55 s after it (`manual`). Minimum sampled claw gaps were 47.11
and 58.60 cm. At fixed 45 Hz the `rush` case slowed and crossed 1.71 s
after the obstacle, with a minimum sampled claw gap of 84.48 cm.

### Installed check (v34k)

The UE 5.9 editor loaded the same DLL as the isolated tests. The archive
`Saved/Crown34_a874284ad33745039db9776edb2c2d11` contains the source
hashes, comparison, drivers, logs and reviews. The build passed 512 arch
transitions, six load checks, 61 isolated scenarios, eight paired lean
runs and the 30 Hz fast run. At walking pace the lean continued after
24 of 24 sampled touchdowns.

`Crown34_main_6beca7193aa54be9a8f757082c7e0b32` moved the start only in
PIE. The main editor matched all 243 swings of the X=8310 reference,
including 42 from paired cylinders through the spheres and rails to the
road. It used 14 spheres and reached X=13660.11. The observer checked
15,483 loaded claw positions, with a maximum error of 0.00242 cm.
X=11095–13140 took 161.33 game seconds in this editor run. The observer
stopped the active command at the test boundary, before the distant goal.
PIE ended with no dirty packages. No level or Blueprint save was needed.

## Shared work in the surface gait (v33c, UE 5.9)

`Live` checks the command, pose and supports before advancing. `SupportsCurrent`
probes the landing list and reuses a result for a goal or planted foot only
when its actual contact patches match. A landing index alone is insufficient:
it can refer to a different grade window. A new dispatch, a redirected route,
a handoff or another commit after a pose publication requires fresh checks.
`CommitChecked` sweeps the intervening transitions, then `Stance` checks the
applied supports and loads. The preflight never substitutes for either.

`FSweepBatch` owns temporary arrays and the last successful claw pose per
foot for a synchronous sweep loop. Only a stationary claw with identical
geometry can skip repeated rays. Movement, normal or penetration changes
require new tests. The shell uses the plan's prebuilt object filter and
ignored actors. Section array descriptors are resolved once per limb pass;
the actor references are still read from the live arrays.

The terrain profile now computes the grade height and pitch together.
`PeakTurn` supplies the adjacent-section angular budget in the planner and
the sweep. The body keeps its load, steering and slope orientation. During
an overlap, `Recover` stages the incoming tilt and `Incline` composes it
with the weighted new swing about the shell centre before compensating the
four chains once. Before accepting the outgoing amplitude, preflight also
checks the fallback with no tilt from the next foot: the residual alone can
exceed the turn budget. The checked prefix stops before the overlap until
the combined pose passes. The stationary four-foot return remains separate.

Coalescing keeps the middle of a swing if the last published pose missed
the curl interval (25–50% of travel). This matters even below 100 ms per
update: a short beat can otherwise jump from a loaded tripod directly to
the pre-landing spread. Unused time stays in the motion credit. At low
frame rates there must be enough updates for curl, spread and touchdown.

`Saved/Opt33_4f27d9552d6e47669d41380cbefb3e72/` contains the results,
comparison, CSVs and drivers. In one standalone NullRHI fixed-60 Hz run per
build, over X=3200–7300, the same 467 swings took 29.745 → 23.949 s of
accumulated `surface_ms` (−19.5%; 9964 → 9968 active updates). Mean
2.985 → 2.403 ms, p95 4.333 → 3.180 ms. This measures work in the gait
timer, not rendered frame rate or travel time.

The isolated build passed 512 arch transitions and six load cases. The
61 PIE cases include the four pace checks at 60 Hz and 15 traffic cases.
The placed course matched all 808 v32e swings to X=13662.48, with 93,879
loaded tip checks and 2.10 mm minimum sampled local clearance. Eight more
100 Hz paired runs checked lean (24/24 walking overshoots, five across
cycles). The fast case at 60 Hz and an extra run at 30 Hz each recorded
curl on 44/44 swings. v33a had rejected the initial residual turn at pose
28; v33b had skipped the curl on slot 4 in a variable-rate run. Only v33c
was installed. The main editor reopened without starting Play.

## Touchdown and recovery (v32e, UE 5.9)

`beholder.SwingLeanDegrees 4` now sets the additional **touchdown**
angle for a full-duration swing. `beholder.SwingLeanSeconds 0.6` sets
that duration. The same smooth duration factor as v31a applies, and
zero degrees disables the effect. `SwingWeight` uses cubic segments
through 0%, 65%, 90% and 100% at 0%, 50%, 80% and 100% of the swing.
`Recover` continues to 105% at one fifth of the recovery interval
(4.2° at the defaults, capped at 5°), then eases back to the base pose.
This is a prescribed angular response about the shell centre.

Recovery lasts up to half the swing duration, capped at 0.30 s and
limited by available transfer time plus half the next swing. The
incoming tilt fades as the next one takes over. At a cycle boundary
`CarryLanding` starts the next plan at the exact accepted touchdown.
If no checked continuation is available, a separately checked return
uses 5–15 stationary transitions on four feet. A safety stop still
holds the accepted pose. The ordinary swing retries at half, quarter
and zero additional lean if required. Overlaps are swept again with
the next swing, and execution rechecks every intervening transition.

Forecast work accounts for these extra sweeps. A late traffic update
can use up to 10 ms of additional preflight at handoff. If stopping
would expose a rear tripod to crossing traffic, the planner can check
a forward exit stride at nominal and delayed start times and require a
safe stopping point. The body is checked against the plan and sockets
against that measured body; this avoids multiplying a tiny rotation
residual by the socket offset. The slope reviewer uses median pitch
with all 12 tips on the corresponding face or pair of rails, since
touchdown now deliberately includes extra pitch and roll.

`Saved/Settle32_4b9d9500b7074b0aa4bad299b22cd671/`: 512 arch
transitions, six load cases, 61 isolated PIE scenarios and eight paired
100 Hz runs passed. The placed copy matched v31a's 808 swings through
X=13662.48, with 93,891 loaded tip checks and a minimum measured local
lid gap of 2.10 mm. In the paired runs 3 of 171 recorded swings needed
reduced amplitude. At walking pace all 24 contacts showed continued
lean after landing, including five cycle boundaries. The final stop
measured 2.168° → 2.277° → 0° with 12 tips loaded. Short peaks may fall
between frames. The installed editor closed during the focused PIE
before the observer exported its data; no main-editor pass claimed.

## Time-dependent swing lean (v31a, UE 5.9, superseded by v32e)

`beholder.SwingLeanDegrees 4` sets the maximum **additional** angle
(0 disables it, capped at 5°). `beholder.SwingLeanSeconds 0.6` sets the
swing time for full amplitude. Values are sampled when preflight starts
a new swing, so already planned steps retain their original settings.
For duration D and elapsed time t, K = clamp(D / fullSeconds, 0, 1).
The extra angle is `degrees * K² * (3 - 2K) * sin²(π t / D)`. D sums
the final planned intervals through touchdown, including mechanical
slowdowns. Editor stalls or waits for traffic do not increase it.

`FPlan::PreflightNext` stages one swing in the existing incremental
preflight, including ahead plans. `Incline` rotates about the shell
centre toward the unloaded socket in the current body frame. It blends
the inverse motion along each lower chain by arc length, retaining the
socket attachment and world head poses. The touchdown pose is the
original plan's. No additional lean is applied during deployment or
opening. If a trial violates a limit or sweep, retry the whole swing at
half, then quarter amplitude, then check the original motion. No time
is added to the planned step. Commit still rechecks all transitions.
The slope reviewer measures terrain alignment with 12 loaded tips.

`Saved/Lean31_6c2a89f3330c4edb9e11b15d45598950/` records 512 arch
transitions, six load cases and 61 passing isolated PIE scenarios.
The placed run matched the previous 808-swing order through X=13662.48.
Eight additional fixed-tick PIE runs paired 0° and 4° in each mode.
`leanComparison.json` and `leanPeaks.txt` record 172 planned swings,
including one half-amplitude retry. Median sampled extra peaks were
1.668°, 0.292°, 0.084° and 0.082° in pace order. These are measurements
on the short straight fixtures, not fixed amplitudes for each mode.

Installed `Lean31_main_cd6076f2c1964905b4025f19e8496128` followed the
same 266 swings from the PIE-only start X=8700 through X=13662.48.
26,949 loaded digit checks; minimum local lid gap 2.10 mm. Matching
2,515 observations to v30g by position, slot and cursor gave a 4.00°
extra peak on the single cylinder, less than 0.00001° difference in
four-foot stance and less than 0.00001 cm head position difference.

## Narrow and curved supports (v30g, UE 5.9)

`FPlan::Traverse` can also start from a level approach when independent
foothold planning fails before committing a route. If the cross-section
has no conventional deck or paired flat tracks, it searches for two
usable lanes on the sampled collision surface. Both front and rear feet
must fit on their respective lanes. The planner uses no actor labels or
cylinder parameters. It looks 70 cm past the detected edge and traces
back to account for staggered ends. It can narrow the stance on the
outgoing deck before the first foot leaves it.

`FitGround` tries successive eye heights. For a curved landing,
`FitClaws` corrects the angle on each spherical orbit against that tip's
local tangent, tracing again after each correction. The three actual
hits define the foot centroid. The swing reserves clearance over the
intervening terrain for the curled claws. A socket-side bias keeps the
arch from flipping as the foot moves under its socket.

`GaitTerrain::SupportBand` intersects the lateral ranges for three
loaded feet and the adjacent four-foot stance at each transfer.
`Distribute` projects along effective gravity, reserves pressure for the
least favourable normal of each tripod and distributes the remainder
over feasible triangles. `Balance` checks net force, moment, minimum
pressure and friction (0.65) including each digit. Full pose preflight
and live contact checks still apply.

This is a bounded search, not arbitrary mesh traversal. The additional
lane search uses centres 32–210 cm apart, centre normal Z ≥ 0.92,
height mismatch ≤ 7 cm and similar longitudinal slopes. It ranks one
pair per cross-section. A viable route may be missed on a tight turn,
rapidly varying profile or if a different candidate was needed.

### Verification

`Saved/Field30_0852b3d7d6aa44818c97a3e11c474ea0/` contains the build
log, source hashes, drivers, `results.json` and `observations.json`.
512 arch transitions, six load cases and 61 isolated PIE scenarios passed.

* The copied level from the normal start reached X=13662.48 with 808
  observed swings without consecutive repeats. The independent reviewer
  checks the finite barrel surfaces, all-12 and mixed support states,
  then the rail and road landings. The placed run used NullRHI at a
  fixed 125 ms game tick.
* The crossing also passed with a 98 cm round beam, a wider ellipse,
  lateral offsets and an 88 cm flat beam. A separate level approach
  crossed a single round beam without a ramp. An 18 cm beam produced
  a refusal on the deck with 12 loaded tips. Removing the single support
  or one of the pair in motion triggered the loss guards.
* Installed `Field30_main_b52b6ee2039d4a8493d76736b955d41b` used the
  PIE-only (8700, 90) start described below. Its 266 swings matched the
  suffix of the copied run through X=13662.48. Across 26,769 loaded tip
  checks the minimum sampled local lid gap was 2.10 mm. Maximum lateral
  tip span changed from 210.49 cm on the deck to 65.86 cm on the single
  cylinder. The largest angle difference within a loaded tripod on
  curved supports was 13.21°. Minimum rail edge margin was 3.70 cm.
* X=10500–11800 took 258 game seconds (about 5 cm/s). X advanced at
  every observation there, with a median tick of 0.333 s in the
  background editor. This does not establish uninterrupted rendered
  motion, target cruise speed or completion of the distant goal.

## Long grades and narrow decks (v29c, UE 5.9)

`FPlan::Traverse` handles a sustained longitudinal slope. It traces a
bounded distance from the current stance, following the measured plane
instead of casting down from a ceiling fixed at the road elevation. At
a break it samples the cross-section ahead for a continuous deck or two
separate tracks. Their centres and widths determine the lateral shift
and stance. A narrow track may need a smaller triangle: the eye moves
up along the contact normal and `FitClaws` solves the same three
spherical orbits again. A centre hit alone never qualifies a foot.

Each planning window ends with four feet on one grade. The next uses
the actual terminal pose, including pitch and the last foot to land.
The longitudinal axis stays horizontal. This lets height accumulate
over successive windows, including on a descent. Each window requires
the normal load, chain, sweep and live contact checks before execution.
An unsupported exit can still leave the creature holding a stance on
the slope. The planner does not promise a route beyond its lookahead.

The extended path is selected when the ascent is still on the same
grade 400 cm beyond the first sample. Cross-sections are sampled every
2 cm out to 440 cm on each side. The ordinary deck candidate needs a
sampled width of at least 186 cm. Paired strips need at least 22 cm
each, 124–216 cm between centres, similar slopes and at most 4 cm of
height difference. These are candidate filters, not guarantees of fit.
The upper limit on the length of an individual search is 26 m. On a
long climb the next search starts early enough to approach an offset
deck. A new window is not a new deployment.

### Verification

`Saved/Rise29_ec80586061b34157b49e017ee7cac1a5/` records the final
build, scripts, hashes, observations and 52 isolated scenarios. Native
checks passed 512 arch transitions and six load cases. The first build
missed a rear approach station; the second reached the deck but the
closing claws would strike the lip. The final path spaces the approach
relative to the seam and reserves the curled tip reach over the lip.

* On the copied level the normal approach reached the old stop at
  X=8906.52, crossed `bp+Pawn12–15` and continued through X=12702.48.
  There were 760 observed swings without a consecutive repeat and
  73,296 loaded tip checks. The new route and grade cases used a fixed
  125 ms game tick in NullRHI. These are not rendered speed tests.
* The mirrored approach and a longer 20° ascent to a deck 1007.28 cm
  above the road passed. The tall test ends on the deck. Removing the
  deck or a rail during traversal held the body, heads, angles and all
  328 points. Without the deck from the start the walker held on the
  slope with 12 contacts.
* Installed `Rise29_main_3ede15c952d34242b84f8704e0565755` used a
  PIE-only start at (8700, 90), translating the host and four deployment
  markers before deployment. It continued to X=12702.48 with 218
  observed swings, 18,450 loaded tip checks and a minimum sampled local
  lid gap of 2.10 mm. Pitch reached +20° and −10°. The tip span on the
  250 cm deck was 210.49 cm; the smallest measured lateral margin on
  either 26.56 cm rail was 3.74 cm. No stationary samples were observed
  across the crest (X=9820–10300). The installed run was focused on
  the new section; the earlier full approach was tested on the copy.
  An earlier observer used an obsolete `bp+Pawn7` transform and exited
  before recording any samples.

## Detour speed verification (v28f, UE 5.9)

See [Going around a wall](#going-around-a-wall-v21-search-v28-steering)
for the steering, footprint and speed rules. The same isolated wall
fixtures were run on both binaries. Times include the approach and exit
over 680 cm of net progress; speeds are medians of straight cycle chords
divided by elapsed game time, not the requested pace.

| Automatic route | v27a time | v28f time | v27a straight | v28f straight |
| --- | ---: | ---: | ---: | ---: |
| Side | 44.46 s | 10.59 s | 30.0 cm/s | 181.3 cm/s |
| Mirror | 44.48 s | 11.28 s | 30.0 cm/s | 184.8 cm/s |

The largest change between consecutive cycle headings dropped from 90°
to 30°. In both directions the stance was already narrower than 220 cm
about 155 cm before the wall. It stayed at 194.49 cm across the wall and
recovered to 244.49 cm. The moving-wall case rerouted and the sealed
passage stopped at the start. The four requested modes gave straight
medians of 30.0, 99.9, 184.0 and 189.5 cm/s on the short side fixture.
The fastest setting did not sustain 350 cm/s.

The isolated placed level took 44.28 → 11.14 s in the X=6120–6720
observation window. Between the exact detour endpoints X=6125.72 and
6725.72 the change was 43.33 → 9.93 s. The final three cycles averaged
89.6, 120.9 and 173.8 cm/s respectively. The installed editor in the
background had a median tick of 333 ms, versus ~18 ms in the isolated
window. Its window time was 131.33 → 120.33 s. The gait retains visible
swing and open-before-load poses even at this low tick rate. The faster
measurement is from NullRHI, not a rendered frame-rate benchmark.

`Saved/Bend28_83c02a5be2394bfba913206202d04712/` records 50 final
isolated cases including the four manual passes and 15 traffic cases.
Native checks passed 512 arch transitions and six load cases. Installed
`Bend28_main_ef47b110761c4188b2125484f45d1c81` matched all 550 swings
through X=8852.27, with no consecutive repeat, 24,261 loaded tip checks,
minimum observed wall clearances of 22.69 cm (tips) and 72.40 cm (shell)
and a minimum local lid gap of 2.10 mm.

## Independent footholds (v27a, UE 5.9)

The ordinary navigation request detects missing ground under either leading
lane before a horizontal ray can see a wall. `FPlan::Footholds` samples a
6 cm grid up to 54 cm either side of each track. Each candidate needs a
three-tip fit and eye clearance. Extra material beyond the toes improves
its score. `GaitFootholds.h` selects a path per socket including the exit,
then interleaves the paths with a bounded search (96 states per layer).
Foot indices in that search are travel-relative; the solver maps back to
the original socket IDs, including the previous landing across commands.

`Synchronize` uses the actual three remaining contacts for each transfer.
It anticipates lift-off with a lateral shift, pitch and roll, and feeds
the planned load shares, reach and phase speed into the arch. Dynamic
reaction, section and collision checks still gate execution. On level
cruise the bend responds to smoothed reactions and reach at the chosen
pace. The four pace fixtures measured median chord distances of
29.59/29.38/28.99/28.87 cm respectively.

The rolling forecast now looks up to four cycles ahead. It budgets the
outstanding sweeps over the available approach time and slows the final
approach to a climb. The whole crossing must pass before starting it.
The time from the first sample of each terrain segment to its first
advancing cursor on the isolated placed level was 15/17/21 ms, compared
with 486/102/5407 ms on v26b. All three advanced on the next observation
in the main editor (~333 ms between samples). Route generation is still
synchronous. These timings measure entry waits, not rendered frame times
or a guarantee of continuous motion under every workload.

### Readiness and limits

| Isolated 350 cm gap fixture | Patches used | Horizontal steps onto patches | Max lateral correction |
| --- | ---: | ---: | ---: |
| Staggered stones | 7/8 | 85.9–103.6 cm | 12 cm |
| Broken, including recessed supports | 8/8 | 78–96 cm | 18 cm |
| 44 cm wide ledges | 7/8 | 99.0–132.1 cm | 24 cm |
| Opposing pitches and rolls | 7/8 | 78.9–102.7 cm | 12 cm |

All four reached the level exit. `tools/review_beholder_surface.py`
checks measured loaded tips against each finite patch, transfer motion,
reaction balance and step order. No stationary intervals were observed
during these swings. Removing a planned stone held the pose; an empty
gap stopped on the near bank. These are temporary PIE fixtures. The
first fixture driver had an early vector-helper and injection setup
error. The original wide broken layout reached the goal but did not
force lateral correction; shifting one patch by 33 cm exercised that
requirement in the final fixture.

This is a local search for broken ground from an aligned level stance
with a level run-out. It scans up to 960 cm from the edge, accepts
surface normals with Z ≥ 0.9, and limits candidate links to 150 cm in
3D and 58 cm of height change. Continuous terraces and connected
inclines retain their station planner. A missing valid path can stop
navigation. The search is bounded and does not guarantee every feasible
crossing will be found.

`Saved/Free27_1f58c6ada7ae4f178e4866433cf0af4e/` contains the isolated
drivers, logs, hashes, `results.json` and `observations.json`. 42 final
isolated cases passed, including 15 traffic cases, along with 512 native
arch transitions and six load cases. Installed
`Free27_main_217d2672ce394db29b5a23cf86c4e320` matched all 562 swings
through X=8852.27, with 25,605 loaded tip observations and a minimum
sampled local lid gap of 2.10 mm. The far goal remains beyond this check.

## Straight-line leg bow (v26b, UE 5.9)

`FPlan::Cycle` requests a 14 cm upward bow for the telescopic straight
cruise profile. `FWave` distributes the quartic rise over the 38 interior
links before contraction, then compensates for their full vector response
to preserve the eye endpoint. The incoming shape blends out over a cycle.
The extra bow is omitted for crouching, narrow stances, waypoint turns,
step clearance and heading changes with a direction dot product ≤0.995.
Applying the same rise after contraction in v26a slowed the fast modes.

The median distance from point 20 to the line through points 1 and 39
on the four flat pace fixtures rose from 21.86–22.31 to 28.79–29.50 cm.
Elapsed game times differed by less than 3% per fixture. These short
tests include starting and braking. Baseline v25d `1c588c0418314be9928d9b36f8943e0e`;
v26b `17052d1452a24f79b30f97a7f0d188e1`, `fd746f3cceb1455e81452336f7c432d7`
and placed `54a45750a7d5467190a6c4b6e397de5f`: 25 isolated PIE passes,
512 arch transitions and six load cases. With permission the four
shortened and repositioned plates (8–11) were saved before staging.
Installed `Bow26_main_6f0eccd9df86421f840420330da6f974` reached X=8852.27
and matched all 558 swings in order. The sampled straight sections measured
28.93 cm in the main editor. Scripts and results:
`Saved/Bow26_54a45750a7d5467190a6c4b6e397de5f/`.

## Connected inclines (v25d, UE 5.9)

At X=6871.27 the earlier demo stopped with navigator result −4. The
approach ramp now leads directly to a ridge and then a valley. The
original scan could not find a level exit within its 720 cm search.
With permission, only the four new external actors `bp+Pawn8` through
`bp+Pawn11` were saved. The planner does not reference those names.

For an ascent, `FPlan::Terrain` looks for opposing transverse normals
ahead. It compares the heights of the two 105 cm lanes over offsets
from −100 to +100 cm, in 5 cm increments. A quintic shift brings the
stance onto the selected line while climbing. Each tripod must fit
independently. The shell follows the upper envelope with smoothed pitch;
swing height instead uses the individual path and two lateral samples.
Shorter steps and earlier lowering near the final lip keep the first
downward reach within the chain limits. The final level stance retains
the lateral offset and ordinary cruise steers toward the destination.

This branch scans up to 40 m of raised terrain (maximum sampled rise
228 cm, up to 64 stations). It still needs a level exit at the end.
It selects one lateral alignment, not a continuously winding path or a
general solution for arbitrary banks. The entire crossing is prepared
and swept before entry. On this layout that is 43 stations, 154 swings
and 32,838 poses. There is a noticeable preflight pause.

### Verification

`Saved/Join25_1a59426a4eb047498b29d9f6540c7563/` contains the build
log, drivers, hashes, `results.json` and `observations.json`. The native
arch check covered 512 transitions and six loads. 38 isolated PIE cases
passed on v25d:

* `97b1adc246d64ce698c8545aaba9a96c`: 34 prior scenarios covering ground,
  traffic, contact loss and inversion.
* `25a06ec10fd74727a1bcbdf6f0998231`: two shorter five-plate routes
  offset to opposite sides, and removal of a future plate on ascent.
  Removal stopped the command with the recorded body, chain points,
  angles and head centres held.
* `1a59426a4eb047498b29d9f6540c7563`: actual placed course on the copy,
  X=10781.06, 626 swings, 293,232 loaded tip checks. The initial hold
  at the ramp was 11.08 game seconds. A separate translated `fulljoin`
  fixture reached the road but the original plates interfered beyond
  its exit; it is excluded from the 38. The fixture setup now disables
  those originals only inside that temporary PIE.

Installed editor `Saved/Join25_main_d00ee2a8753041cca10dd799941d217a.json`:
the observer reached its 1020 s limit at X=10638.29 before the X=10780
marker, so the whole-run assertion did **not** pass. Navigation was still
active. Independent sample review confirmed all four mixed-support
transfers (road, ramp, ridge, valley, road), 12 loaded tips on the road
again, and subsequent ordinary steps. All 614 observed swings match the
copy's prefix with no consecutive repeat. The hold before the ascent was
3.00 game seconds. No sampled stationary intervals during the joined
swings; minimum measured shell gap to the five plates 45.12 cm. Play
ended and no packages were dirty.

## Time-dependent crossings (v24)

`GaitPrediction::FTraffic` keeps per-body observations of movable collision
components blocking Visibility within 32 m. It uses physics velocity or
successive world bounds for kinematic components. It drops stale observations
and treats discontinuous kinematic jumps above 18 m/s as teleports.
Speculative poses share the observations but never advance sensor time.

`FPlan::TimedCruise` compares travel at 0.25, 0.5, 1, 2, 3, 4 and 5 game
seconds. The travel estimate integrates acceleration and braking in at most
50 ms increments. Relative line/box intersection between checkpoints accounts
for both bodies moving, the footprint and an uncertainty margin that grows
with prediction time. The conditional choices are straight, slower, faster
in automatic mode, left, right and yielding on four supports. A manual pace
limits the speed options. A changed velocity invalidates tentative strides.

An alternative must pass approximate reach and balance at the first four
checkpoints, then the real next-cycle solver. Before applying a transition
the live planner checks the imminent path against moving bounds, and still
requires the existing world, poses, claw contacts and command guards.
The obstacle model extrapolates translation, not rotation, acceleration or
another actor's intent. Future poses and arrival times are estimates. A new
obstacle may still force an emergency hold; stopping the gait cannot stop
another actor from entering its occupied space.

The speed/direction choice is for normal level cruise. The solver models
one steering stride and then a return toward the goal. It tests the faster
and turning options again with 20% longer travel time. A slowdown or turn
must also leave a place to stand if the following step is refused. During
yield the same navigator retains its command and checks the four loaded
feet; retry after 0.1 s or a traffic revision. The short-range guard uses
the next 0.5 s of scheduled poses, including the other surface modes.
This does not make a moving component a valid foothold.

Blueprint `TravelForecast(Body)` returns choice, nominal time to conflict
(-1 if none), seconds, world centres and cm/s. Choices 0–5 describe a
cycle-entry estimate (continue, slow, accelerate, left, right, yield).
Choice 6 instead samples the swept part of the actual route from its
current cursor; the arrays can be shorter than seven. Choice -1 means
no data. The two kinds of time origin should not be mixed.

### Installed v24d, 19 December 2026

UE 5.9: 512 arch transitions, six load cases and 35 isolated PIE scenarios
passed. `Saved/Time24_65d83bbf9f74432d84f07bb8450b7b47/` contains the
scripts, test logs, `results.json`, hashes and swing sequences. Receipt
names are `Saved/Time24_<trial>_<suffix>.json`:

* `08c6d21c9fe341909b7b78ec0d708cf6`: `cross`, `opposite`, `early`,
  `late`, `gate`, `reverse`, `quick`, `rush`, `swerve`, `laneleft`,
  `laneright`, `yieldloss`, `yieldtarget`. A moving box crossed in either
  direction. For `cross` and `opposite` the first slower cycle began
  378 cm before the intersection. Early and late traffic kept the requested
  pace; the lane pair steered in opposite directions. `gate` waited on
  12 tips. During a wait, floor loss and target movement stopped the command
  with body and lower head positions held. In v24b a long lateral prediction
  stranded the body on `swerve`; the one-stride return and stopping check
  replaced it. v24c repeatedly issued commands while waiting; v24d retains
  the same serial during a yield.
* `94360c9dc8174be5b60131c535d9d378`: `window` and `manual` used the same
  crossing, 520 cm ahead, transverse speed 310 cm/s. Auto chose acceleration
  and crossed 1.51 s before the obstacle centre. With pace 3 as the ceiling
  it slowed and crossed 2.07 s after. These are sampled centre passage
  differences, not clearance guarantees. Across the 13 completed traffic
  routes, minimum sampled shell/box and toe/box gaps were 93.55 and 20.00 cm.
  The remaining 19 cases are the v23 isolated regressions except `placed`.
  On one 20° `ramp` schedule the largest distance to the closest-in-time
  observed position at the seven checkpoints was 0.162 cm. This measures
  playback of a precomputed route, not accuracy of future traffic estimates.
* `65d83bbf9f74432d84f07bb8450b7b47`: `placed`, 13,415 observations.
  `main_68e62b7c6cb34d4b95ebe2dbc9b8ad6d` in the installed project matched
  the 498 swings in order through X=7652.27, with 68,712 loaded toe checks.
  The moving boxes existed only in isolated PIE. The main demo uses the
  level's existing obstacles. Play ended with no dirty packages.

## Coupled terrain planner (v23)

`FPlan::Terrain` replaces the separate incline and ledge placement lists.
It samples height and pitch in a local travel frame, splitting the profile at
changes in slope or height. A potential landing must fit the actual tripod
in each lane. Centre-line height alone never authorizes a landing.
`GaitTerrain::Search` finds a low-cost path through pairs of fore and hind
stations. It trades extra steps against reach, height changes and loss of
stance width. A narrow strip can be crossed without loading it. A usable
terrace must have support before the next terrace is entered.

`Synchronize` looks at the preceding and following triangles to choose the
start and end of body travel during each swing. It fits the shell height
and pitch to the local profile. Body translation and pitch use shared
Hermite tangents at lift-off and touchdown. Every lower chain is rebuilt
in its moving socket frame, including those whose eyes are fixed in world
space. The solver checks acceleration across contact changes and can
lengthen time to satisfy the friction and moment constraints. The regular
per-pose collision, claw, joint and command checks still apply.

The search is bounded. It starts from a level, spread stance, with the
two foot rows approximately perpendicular to travel. The profile samples
the centre and both 105 cm lanes every 4 cm, considers raised terrain up
to 140 cm above the starting road and requires room for a level exit.
The graph tries three preferred spans; it does not search arbitrary
sideways placements or all possible foot orders. Ordinary cruise,
crouching, detours and piercing-grip transitions retain their own planners.
Pending forecasts can be discarded and rebuilt; loss of a required support
during a committed crossing stops it rather than improvising a landing.

On a slow clock, terrain forecast checks use a soft time budget of 16% of
the frame (2–50 ms). At handoff the checked prefix is retained. Any remaining
sweeps run on the supported stance with 22% of the frame (4–70 ms). The
first lift still requires a complete preflight. Motion credit does not accrue
while waiting. The time budgets do not cap the cost of a single query.

## Incline with a drop at the far end (v22, historical)

The ground navigator looks for an upward-facing slope along the approach
ray, computes its intersection with the road and leaves a flat staging
area for the front feet. Successive vertical probes test the measured
plane; a binary search refines the upper lip. Neither the level actor's
name nor its transform is a navigation input.

This manoeuvre targets a straight approach, a planar climb and a lower
landing back at road height. The planner fits the individual tripods on
both sides of the seam, along the incline and beyond the lip. It prepares
the far-side placements before loading the ramp. Each swing transfers
weight onto the other three feet. Body pitch blends into the grade and
back through level as the front feet reach down. The rear feet stay on
the incline until the front pair can bear weight beyond the lip.
The surface normal of each planted eye is independent of body pitch.
The final stance restores the original orientation and footprint.
Search bounds are a 230–650 cm horizontal run, rise up to 140 cm,
normal Z between 0.89 and 0.995 and a nearly square approach. These
are admission bounds, not guarantees of passage. The target must leave
room to finish the descent. This does not solve arbitrary terrain or
a second ramp attached at the top.

## Going around a wall (v21 search, v28 steering)

The regular long-step navigator can take a ground detour when a wall
blocks the body and neither a crossing nor a crouch fits. It looks for
an exit on the original line up to 600 cm ahead, then up to 800 cm if
necessary, without going past the commanded range. If the ground and
surface searches both fail, the navigator stops rather than taking
straight steps towards the wall.

The ground search tries two footprints, with nominal half-spans of
80 and 64 cm instead of the open stance's 105 cm. These dimensions
refer to foot centres; the claws extend farther. Each candidate checks
the four socket-relative placements, ground around each tripod, balance,
and swept space for the body, mid-leg and raised foot. A small turn
penalty discourages alternating between grid axes on the return path.
The chosen width travels with the waypoints. Turning does not rotate the
footprint independently of the body.

The 40 cm cells now describe the free corridor, not the cadence.
`RoundGroundPath` joins collinear cells, trims the adjacent runs at
corners and tries tangent arcs of decreasing radius. Each chord needs
clearance for the compact footprint, and its endpoint needs support.
If a corner cannot be rounded, the speed plan brakes there. On an open
exit the route rejoins the original line early to leave room to accelerate.
`Preview` blends the entry and exit tangents into its reference curve
before solving for body positions and support pressure.

The ground planner also sweeps the 105 cm footprint. It narrows the
stance before the first tight edge, stays compact through the last one,
then opens out on the clear stretch. Each foot can correct its offset by
at most 20 cm in addition to travel. Actual tip probes, chain, collision
and load checks, and the last-landing guard still apply.
If the next edge cannot be prepared, the planner can reject its first
direction and run one new search from the supported stance to the same
exit. A failed live swing does not trigger a mid-air change of route.
Ground detours and approach corrections now use the selected pace
(automatic cruise target 200 cm/s). Each bend adds a speed bound
`sqrt(210 * radius_cm)` to the braking envelope using the remaining
path length and 300 cm/s² deceleration. The terminal bound includes
aligned travel beyond the local exit up to the commanded stopping range.
The next open-road cycle can be previewed before the final touchdown.
If link rotation stretches a telescopic cycle, the planner can compare
it with a conventional arch. The target speed is not guaranteed: turns,
stance changes, joint limits, safe landings and frame time still matter.
This detour gait requires locally level ground. The bounded search can
miss feasible paths.

## Rolling footholds and consecutive obstacles (v20)

While a ground segment runs, `Forecast` extends a chain of up to three
future cycles (12 ordinary steps). A successor starts at the predicted
touchdown with the same feet, sections, body, exit velocity, drop and
last foot. Only a swept prefix is extended. Each tick can generate one
segment or spend a soft 2 ms on a batch of sweeps. A short beat may end
before the whole window fills. A multi-landing crossing already has its
own 12 or 20 steps. Invalid predicted patches, pace changes and pursuit
retargets discard the affected preview. Handoff requires a complete
first segment and a live stance check; actual transitions are swept again.
This is local lookahead, not a search over every possible foot sequence.

`FSample::LastLanding` changes on touchdown only. Body transfers, height
changes, a stopped plan and a fresh command inherit the last accepted
foot. The ordinary gait can start on the opposite side. Station pairs
change the first lane if necessary, and surface transfers exclude the
last foot when scoring the support triangles. The sweep rejects a repeat
independently. A lost support that would require an immediate repeat
cannot start a repair swing; motion stops at the last accepted pose.

The 600 cm headroom sweep used to require one crouch depth through
both a ceiling and the next low barrier. A forward probe at 12 cm above
the road classifies the low face, including the extra reach of the
sphere's end cap. The overhead test ends before that face. This leaves
room to stand again, brake and set up a separate crossing. Full body,
eye, claw, tube and balance checks still apply.

For a square approach to a narrow, horizontal-topped barrier, the planner
tries a ground-to-ground crossing (depth 4–42 cm, height over 12 through
65 cm). Six pairs of placements bring the rear feet forward, move the
front feet across, straddle the obstacle and recover the wide stance.
Each pair moves one foot at a time. Only the four actual crossing swings
need the extra lift. The top is measured but carries no load. The wide
deck sequence below still uses the top. Neither set of search bounds
guarantees that the approach stance, reach and far bank are feasible.

## First placement and stride motion (v19)

`AdvanceGaitDeployment` starts with the four lower chains folded. The
demo's markers define the approach rays; the ground under each ray still
needs a valid tripod. The body holds its starting transform throughout
setup. All four feet extend directly from their sockets, turn and open in
air, then lower together. The 120-sample route has no loaded contacts
until the final landing. This is initialization, not a supported jump.
The surface navigator inherits the accepted stance. The v18 conversion
below remains available for callers that already have a closed stance.

During a swing, folding a claw brings its tip closer to the eye axis,
but further toward the floor. `GaitClaws::Curl` limits this extra reach
by the available lift. The pulse ends before touchdown; the loaded toe
positions and the roll of each planted eye are unchanged. The ordinary
stride introduces a moving bend between links 1 and 39, with the ridge
travelling from the socket toward the eye. Its endpoints and endpoint
tangents vanish. Higher speed increases lift and curl. The wave follows
the current arc length of the chain; short step times limit its amplitude
and reduce vertical motion of the body. That motion enters the pressure
preview before the force and moment checks.
The clock always publishes an open in-air pose before it loads a landing,
even if a long frame would otherwise skip the entire descent. This gives
the head rig a frame to consume its final angles. For the four lower
heads the runtime rig and mesh tick in `TG_PostUpdateWork`, after the
navigation timer, with the mesh dependent on the rig. Merely separating
the final two poses still allowed a stale curl while the eye descended.
The four flat-ground pace fixtures therefore check the lowest **free**
mesh-bone landmark as well as the loaded tripod positions.

## Three-point walking contacts (v18)

For a pre-existing closed-claw stance (the v18 demo), the navigator
converts one foot at a time. It unloads the foot, lifts the eye, turns the
last section toward the surface, opens the existing rim and lands. After
setup the four lower feet have 12 contact points, or nine during a swing.
On pierced surfaces it keeps the same spread during extraction and insertion.
The four upper sockets are independent. This is specific to the surface
navigator, not a new behaviour for every standalone `AimLimb` command.

`GaitClaws.h` uses the three tip landmarks and orbit axes of `BP_Lapa5_Head`
in HeadMount space. The landmarks come from the bone-local tetrahedra in
`tools/fixtures/lapa5_claw_vertices.json` transformed at zero opening
(`Saved/Tripod18_geometry_69f808fa60b74d2fbb2bffdb0ce32f75.json`).
Recalibrate if the mesh, pivot, scale relationship or rig changes.

`FitClaws` aligns local +Z with the inward normal, then sweeps the
enclosing lid sphere (radius 27 × mount scale) plus **0.2 world cm**.
The eye centre stops an additional 0.01 cm outside the limit. This
maximizes radial reach on the outward arc for a fixed orientation on a
plane. Each orbit is inverted separately, probing along the normal at
the resulting tip and correcting depth and the projected centroid.
Uneven patches can give three different angles. This is a bounded local
search, not a global optimization over all possible rolls and terrain.
An unsupported, unstable or obstructed placement must be replaced or
the route stops. Load does not change the spread.

`SurfaceContacts` still returns the four resultant locations and forces.
For an open foot the location is the centroid of the three surface hits;
it need not touch the surface itself. `ClawContacts` returns parallel arrays
of slot IDs, surface hits, normals and forces, three consecutive entries per
loaded tripod in Circle_004, Circle_003, Circle_005 order. The reaction is
split equally, preserving the moment about the body. Each patch has its
own component, transform, normal, backing and friction/capacity checks.
On a climb all three require the existing pierceable material. The 8 mm
insertion is measured from the surface; it is not subtracted from the
lid clearance. The driver publishes the angle vector through `PublishLeg7Lid`
so the existing material and skeletal controls share one command.

`tools/review_beholder_surface.py` verifies loaded bone landmarks, slip
between consecutive observations, force splitting, moments and planar
clearance. A finite raised tile under one tip cannot be extended into
an infinite plane under the eye. Use sphere overlap against the actual
geometry for such cases. These are kinematic checks, not GPU skin reads
or a contact simulation of all faces of the claw meshes.

## Crossing a raised block (v17)

On a straight ground approach with a travel limit above 20 cm, `CrossLedge`
looks for a rectangular obstacle with two nearly perpendicular faces and
a horizontal top on the same collision component. The front and back
edges are measured along the actual direction of travel. The ordinary
12 cm lift limit still applies to ordinary steps. This separate manoeuvre
considers heights above 12 through 65 cm and depths 80–150 cm, with
room to regain the normal stance on level ground beyond the far edge.
Those are search bounds, not a guarantee of passage. The approach must
be square to the obstacle, with the four lower feet in normal spread.

Ten pairs of foot targets are checked before movement. Each foot moves
on its own, with the other three loaded. The forefeet land on the top,
the body rises, the hind feet join them, then the sequence extends onto
the lower ground on the far side. A claw lifts clear before travelling
across the edge. Body transfers use all four supports and slow down if
their planned acceleration exceeds 240 cm/s² or balance fails. The whole
sequence is swept before execution. All planned landings are rechecked
live; a lost patch stops this multi-landing plan at the accepted pose.
The vertical faces need no piercing tags because no foot loads them.

## Automatic crouch on the ground (v16)

An ordinary destination is sufficient. The navigator sweeps a sphere
3 cm larger than the shell along up to 600 cm of the intended path. The
test starts at the normal walking height even when the current pose is
lower. A second sweep checks whether the obstruction can be passed low;
if so, a binary search chooses a whole-centimetre drop. The maximum is
45 cm, reduced if necessary to reserve at least 6 cm below the shell
relative to the highest planted foot. This is a planning margin, not a
guaranteed minimum clearance of every animated part.

The Beholder brakes on approach and uses the cautious pace in the low
passage. It lowers on the move when space permits, or holds all four
feet while lowering at a close entrance. It keeps the drop until the
upright sweep clears, including the trailing edge. A goal under the
obstruction can be reached while crouched. A blocked upright **and**
low sweep triggers bypass search on the normal long-step route.

The shell and all sockets move together. The leg solver keeps planted
heads in world space. During vertical easing the horizontal support
equation uses `g + acceleration.z` and the current centre height above
the contact plane. The normal force sum in body weights is now
`1 + acceleration.z/980`. The same swept-pose, joint, grip, friction
and moment checks apply. The planner does not shrink the collision
shape or change the level geometry to fit a passage.

## Continuous steps

`GaitDrive::FStride` builds a speed envelope from the preceding cycle,
the requested speed and the distance available to brake. The nominal
acceleration and braking rates are 240 and 300 cm/s². Each interval has
duration `2 ds / (v0 + v1)`. The support preview uses unequal time steps
and a curved reference tangent from the incoming direction. It projects
the requested centre of pressure into the current support triangle,
solves the tridiagonal system, then checks the resulting forces, friction
and moments. These are planned speeds and accelerations; the solver can
lengthen a cycle to respect the joint-rate limits.

The lower legs' vertical reactions are averaged over a window around
each sample. The difference from equal loading drives a bend in each
chain and a lean towards the supporting legs. A change of direction
adds banking. The envelope returns to neutral at the cycle seam. The
planner rotates the actual body around the shell centre, so all eight
socket transforms follow. It solves back from the planted head's world
orientation to the last section in the rotated root frame. Tilting the
shell must not drag the closed claw across the ground.

## Path selection and loss of support

`GaitWaypoints.h` searches a graph of centre positions and surface
normals. Tangential travel and a change of supporting face are separate
edges. A floor-to-ceiling inversion requires an intermediate wall.
Each candidate has a shell sweep, support probes and a static balance
test. The graph is a coarse guide. Ground segments can enter the rolling
preview; face changes are solved one segment at a time. Search uses
40 cm cells and a limit of 384 expansions per search; the ground
obstruction lookout extends up to 600 cm. This is local planning, not
an exhaustive search over a level or arbitrary curved geometry.

For a gap, each foot searches along the route on either side of its
usual landing. The four positions need not advance the same distance.
Reach, clearance, a stable support triangle and the original movement
limits still apply. A loaded claw cannot be supported by empty space.

If an intended landing disappears, the planner tries nearby patches
along the surface tangents, reshapes the remaining swing and checks
the revised motions before using them. Losing a planted contact is
different: the body must be able to hold still on the other three
legs before replanting. The planner never transfers a second foot
during a swing. If it cannot establish a safe replacement, motion
stops at the last accepted pose.

## PIE evidence

An isolated Win64 UE 5.9 editor opened a copied `Lvl_ThirdPerson` with
`-NullRHI`. The test driver used transient geometry and sampled the game
world after Slate ticks. `tools/review_beholder_surface.py` checks loaded
claw landmarks, reaction sums, support friction and moments against the
recorded contacts. These runs measure movement, not rendered FPS.

### Installed v23d, 19 December 2026

UE 5.9 isolated build: 512 arch transitions and six load cases passed.
20 PIE scenarios passed (`Saved/Sync23_<trial>_<suffix>.json`):

* `3918739d913a4961adfbd2624072df65`: `placed`, 14,843 samples,
  147,630 loaded toe checks. The three crossings planned 20, 12 and 32
  swings respectively. Measured stationary time as a percentage of each
  complete segment (including preparation), using the same displacement
  threshold of 0.00001 cm and elapsed game time as v22b:

  | Crossing | v22b | v23d | v23d forward travel during sampled swings |
  | --- | ---: | ---: | ---: |
  | Raised block | 81.84% | 0.54% | 156.49 cm |
  | Narrow barrier | 83.76% | 0.00% | 127.37 cm |
  | Incline and drop | 88.42% | 1.87% | 257.91 cm |

  For successive observations of the same free foot, all three crossings
  went from 100% stationary to 0% with no backward X observed. Boundary
  intervals are excluded from this swing-only metric. This is sampled
  motion, not a frame-rate guarantee or a claim of uninterrupted velocity.
* `1460b1b4b00c4c9e8bbb891da2a0d4b8`: `split` (34/41 cm left/right),
  `ramp`, `gentle`, `removed`, `bank`. Removal held the accepted pose;
  an obstructed high-drop landing stopped the approach.
* `e6c7edceb5334276a6358a2e78194877`: `steps` (29→51→21 cm),
  `long` (242 cm), `offset`, `ridge` (64 cm), `newthin`, `moved`, `side`,
  `change`, `sealed`, `gap`, `turn`, `invert`, `loss`, `target`.

v23a encountered the steep exposed end of the inclined plate. The solver
now distinguishes short descending non-supporting faces from landings.
v23b missed the seam in `split`; the three-lane envelope replaces the
single-component requirement. The wall observer switched to the ramp
before the new exit at X=6725.72; the observation window now extends to
X=6800. In the background editor v23c had 24.67 game seconds from ramp
entry to first motion. With v23d this was one observation interval (0.33 s).

Main `Sync23_main_43d37f96779b420792382b94f92c616e.json` matched all
498 observed swings in order, no consecutive repeats, 18,825 loaded
toe checks, 12 contacts restored at X=7500.27 and still moving at
X=7652.27. PIE ended, no dirty packages. Scripts, metrics, logs and hashes:
`Saved/Sync23_3918739d913a4961adfbd2624072df65/`.

### Installed v22b, 19 December 2026

Saved only the approved external actor `bp+Pawn7`, at (7160, 50, 1350),
scale (0.265625, 15.09375, 4.375), pitch −70° (upper surface +20°).
The prior stop was at X=6715.28 after the wall. v22a refused commit
208→209 on both incline fixtures: it subdivided a 0.011 cm centring
correction between two transfers. v22b holds the actual body pose for
such small corrections and checks the new support triangle there.

Isolated UE 5.9: 512 arch transitions, six load cases and 13 PIE scenarios
passed. Receipts are `Saved/Ramp22_<trial>_<suffix>.json`:

* `33678c8388b644c9ba9afdcaf811059d`: `ramp` (20°), `gentle` (15°),
  `bank` (blocked landing stopped before climbing), `removed` (removing
  support during ascent held the accepted body, points and head poses).
* `4333d1a0acf94451ba2b253380775df2`: `side`, `change`, `sealed`, `gap`,
  `invert`, `turn`, `loss`, `target`, including expected refusals.
* `a8dcaa766752481382353b6c8e582b2b`: `placed` recorded 15,717 samples
  over the combined course. The ramp had 349.75 cm horizontal run,
  127.30 cm rise, 32 landings and 2,881 planned poses.

Main automatic Play `Ramp22_main_d11be9e04ce0473f8164e6a5ad32682c.json`
matched the copied course's 509 observed swings in order, with no immediate
repeats. The body reached +20° then −10.31° and returned to level on
12 toes at X=7511.02. Minimum sampled shell gap to the ramp was 20.66 cm.
19,998 loaded tip checks passed. Still moving at X=7651.01 when recording
ended; PIE closed, no dirty packages. Archive:
`Saved/Ramp22_a8dcaa766752481382353b6c8e582b2b/`.

### Installed v21b, 19 December 2026

Saved only the approved external actor `bp+Pawn6`, at (6390, 40, 1450),
scale (0.265625, 7.546875, 2.5). The opening runs from Y=417.34375 to
680. Previously the navigator stopped at X=6235.28. The new 32-waypoint
route starts at X=6115.28, narrows the stance before turning, crosses at
Y≈540 and rejoins Y=180 at X=6715.28.

* The isolated editor passed 512 arch transitions, six load cases and
  11 PIE scenarios. `Saved/Bypass21_placed_84501f5c07224a19ad6bddd0e1567144.json`
  reached X=6851.29 after the wide block, crouch, hurdle and bypass.
  Minimum sampled wall distances: toes 27.91 cm, shell 72.01 cm.
* `Saved/Bypass21_<trial>_c069baa62c6942eaa4854fca2298557d.json`:
  `side`, `mirror`, `change`, `sealed`, `detour`, `gap`, `invert`,
  `turn`, `loss`, `target`. Moving the wall switched the open side;
  the planner replanned from (3360, 540), narrowed to 162.49 cm and
  returned to (3880, 180). The sealed road held the initial stance at
  segment zero. In v21a it had continued forward for seven segments.
* A slow-task refusal interrupted the first main observer at X=6121.60
  (`a7af8192dc1b4863a3958fbdaa59516b`). With a completion signal from the
  post-tick observer, `Saved/Bypass21_main_14e4bd94a16d4090b4d846d5b43968a7.json`
  reached (6852.89, 180.04) still navigating. All 461 observed swings
  matched the copied road in order, without consecutive repeats. The
  loaded toe span narrowed from 244.49 to 194.49 cm and recovered.
  16,308 loaded toe checks passed; sampled wall gaps were at least
  28.46 cm for the tips and 72.02 cm for the shell. PIE ended cleanly.
  Archive: `Saved/Bypass21_84501f5c07224a19ad6bddd0e1567144/`.

### Installed v20b, 19 December 2026

The user-approved `bp+Pawn5` was saved as its own external actor at
(5970, 200, 1240), scale (0.265625, 10.0625, 2.5). The former stop
at X=5332.725 reproduced in v20a: the low sweep touched the barrier
624 cm ahead while the 600 cm classification ray missed it. Extending
the probe by the inflated shell radius fixed this boundary in v20b.

The isolated editor passed 512 arch transitions, six surface load cases
and 16 PIE scenarios. `Saved/Sight20_<case>_<suffix>.json`:

* `67d56daf0e014b00ae67173e1c6d0c85`: `placed`, `thin`, `old`, `starter`.
  The copied road reached X=6320.90, 335 observed swings with zero
  consecutive repeats. The wide deck used `46204620204646204620`, then
  `2604`. After the 44 cm crouch and recovery, the 55 cm high, 26.56 cm
  deep hurdle used `026402640264`. All 12 toes were sampled above it,
  with 13.59 cm minimum sampled vertical clearance. No contacts on top.
  71,283 loaded toe checks; minimum sampled planar lid gap 2.10 mm.
* `a0a22a2781914ec296cb5bc6613e4de4`: `walk`, `normal`, `run`, `fast`,
  `uneven`, `toe`, `invert`, `weak`, `gap`, `loss`, `target`, `turn`.
  This includes the expected controlled stops. The isolated verbose logs
  recorded completion of the third forecast, including at X=5716.725.

Main automatic Play reached the same X=6320.90 and was still navigating.
`Sight20_main_road_db8dd2465f314afbb27a648e761684f1.json` recorded
334 swings. The whole-file slip review flagged segment 1, cursor 24→36:
the RPC observer missed the entire intervening swing. The two windows
on either side passed separately. A new main Play with a post-tick
observer (`Sight20_early_e94d5693118744a38871c0079b72df4c.json`) matched
both endpoint body positions and all toe locations exactly, sampling
slot 2 at 30 and 34 with zero load and nine supporting toes. The first
two segments of this repeat and the remaining segments of the original
matched the isolated order. The missing interval in the original trace
remains unobserved. Both main Play sessions ended with no dirty packages.
Archive: `Saved/Sight20_67d56daf0e014b00ae67173e1c6d0c85/`.

### Installed v19e, 19 December 2026

`BP_BeholderGaitDemo.AdvanceDemo` calls the deployment solver until
landing, engages stance and requests navigation. `StopDemo` releases
the deployment. The Blueprint compiled and both graphs matched readback
after save (`Saved/Stride_b6001e323ab14cb980e43370533bfbeb/`).

Main PIE: `Saved/Flow19_main_road_c4d7ead8a0234535a666726e07c0bc5f.json`.
At 3.27 game seconds the first claw was already at 68.76° with 13.42 cm
remaining above the road. The first observed stance had 12 contacts at
4.27 s from Play (2.67 s from the first deployment observation). All 12
stood on the 55 cm block at X=3490. The body descended and continued to
X=3872.71 before cutoff. The review checked 2,964 loaded tips and 281
frames of lid overlaps, with no overlap and a minimum planar gap of
2.10 mm. The editor was throttled to about three samples per second.

The isolated editor passed 14 scenarios. Reports are named
`Saved/Flow19_<case>_<suffix>.json`:

* `e3de1d4ccce449489bb4f163f09d1bc6`: `placed` crossed the block,
  cleared the narrowing, lowered 44 cm under the slab and recovered
  before X=5783.10 (51,108 loaded tips). `old` cleared 5 cm. `starter`
  lost the floor while opening at sample 65; all 328 points, heads,
  angles and body held, without claiming stance.
* `419bec502f4e4ff5ac4ee20e2ca5aca9`: `walk`, `normal`, `run`, `fast`
  showed in-air curl and reopening on each foot, minimum sampled free
  tip height 1.79 mm above the floor. This is distinct from lid clearance.
  `uneven`, `toe`, `loss`, `target`, `gap`, `invert`, `weak` covered a
  1.5 cm tile, single-tip loss, floor loss, goal change, a 40 cm gap,
  floor → wall → ceiling and refusal of insufficient grip.

The first running cycle is capped at 32 cm to blend out of the standing
arch. The longer outward links take less of the extension via differential
scaling; a 38 cm fallback can keep the telescoping shape at speed. On
the flat fixtures the middle cycles ran near 30, 100 and 200 cm/s for
the first three modes. The fourth requested 350 cm/s and reached 285
cm/s over one cycle on a 528 cm route. Short holds remained (up to 56 ms
sampled after departure, including arrival). These are `-NullRHI` game
times, not rendered FPS or a guarantee of uninterrupted motion. Scripts,
logs and hashes: `Saved/Flow19_e3de1d4ccce449489bb4f163f09d1bc6/`.

### Installed v18c, 19 December 2026

In the main editor the placed demo converted all four lower feet before
departing. On the road the angles were 68.755°, 68.678°, 68.705° and the
three sides measured 30.90, 30.91, 30.87 cm. At X=3490 all 12 tips stood
on `bp+Pawn4` at Z=1365. The body descended to Z=1415 and continued to
X=3873.30 before cutoff. There were 2,658 loaded-tip checks and 253 frames
with separate 6.95 cm sphere queries at the eyelids, no overlap. Minimum
sampled planar gap: 2.10 mm. See `Saved/Grip18_main_road_418a193a318a4e8c82765f277055025e.json`.

The isolated `-NullRHI` editor passed nine scenarios:

* `330492e5809f4dcba970396613562520`: `placed` crossed the 55 cm block,
  negotiated the narrowing, ducked 44 cm under the tilted slab and stood
  up again by X=5780.51 (62,211 loaded-tip checks). `old` crossed 5 cm.
* `475e158f296a49569a2c8e34bf9dd11c`: `uneven` raised one tip 1.5 cm on
  an 8 × 8 cm tile. Its angle changed to 73.503° while its neighbours
  stayed at 68.678° and 68.705°. `toe` removed just this tile during
  another foot's swing. `loss` removed the floor and `target` moved the
  goal; all three stopped with the body, 328 points, head positions and
  angles held. `gap` crossed 40 cm. `invert` went floor → wall → ceiling
  (34,464 loaded-tip checks); `weak` refused insufficient grip.

Reports use `Saved/Grip18_<case>_<suffix>.json`; scripts, logs and
hashes are in `Saved/Grip18_330492e5809f4dcba970396613562520/`.
The first build hit the narrow passage and the exit from a puncture.
The final version reserves lateral room for the toes and extracts them
along the normal before rotating. Rendered FPS was not measured.

### Installed v17c, 19 December 2026

`bp+Pawn4` is saved at (3490,190,1240), scale (1.0625,10.0625,2.5).
Its top is 55 cm above the road and 106.25 cm deep. The main editor
demo recorded all four contacts on top at X=3490, centre Z=1470,
and returned to Z=1415 beyond the block. It continued to X=3872.74
with valid stance and folded upper legs before test cutoff. The reviewer
checked 848 loaded contacts. Peak lateral displacement was 14.7 cm.
The crossing segment including preflight took about 50 game seconds
in this background editor run (`Saved/Ledge17_placed_road_eccb94a01056432fb7c76a486134467a.json`).

The isolated demo in `Saved/Ledge17_placed_076b0086f3d64babbe6a59041899bd2a.json`
ran from X=3200 to X=5782.31. It completed 20 transfers over the block
in about 40 game seconds including preflight, then crouched 44 cm under
the tilted slab and rose again. The reviewer checked 22,024 loaded
contacts. The other four cases with this suffix covered a 31×90 and a
60×135 cm block (height × depth), the earlier 5 cm step, and removal
of the block during a swing (stopped with invalid stance, preserving body,
head mounts and 328 points). Scripts, logs and hashes are archived under
`Saved/Ledge17_076b0086f3d64babbe6a59041899bd2a/`.

### Installed v16b, 19 December 2026

The saved `BP_ObjectToSearch6` is now at (5300,240,1510). The placed
demo in the copied level ran from its normal start at X=3200 through
the tilted slab to X=5781.59 with the original distant goal. The shell
centre dropped from 105 to 61 cm above the road, then returned to
105 cm by X≈5615. The minimum sampled shell clearance was 3.11 cm
at X=5508.36, measured from the shell bounds sphere to the oriented
cube using its live world axes and scale. This is a sample minimum,
not a continuous bound on all meshes. The reviewer checked 9,231
loaded contacts (`Saved/Duck16_demo_53878769a4b9451bbed1a793138a24c8.json`).

The main editor recording `Duck16_placed_road_b7049f47b6c74f128c075f1f9e3399d4`
ended during PIE teardown at X=5450.26 with the full 44 cm drop, still
moving. Only the copied-level run above verified the exit from a normal
demo start. The editor later showed an unsaved edit to `bp+Pawn4`;
the copy used the saved version.

`Saved/Duck16_1939906f03a24db599e3254dc594fba0/` holds the scripts,
logs and installation hashes. The five isolated receipts with that
suffix passed: `user` (X=4770→5800 under the saved slab), `duck`
(118 cm passage, 40 cm drop on the move), `short` (close entrance,
20 cm step limit, stopped crouched at the goal), `exit` (restored
height at a goal just outside), and `bypass` (95 cm opening, walked
around it with 125 cm peak lateral offset). The build also passed
512 arch transitions and six load cases.

### Installed v15d, 19 December 2026

`Saved/Walk15_423622e8f1264e06b7dee2857b66d289/` contains the build and
PIE logs, scenario scripts and hashes. The twelve `Walk15_<case>` JSON
receipts next to that directory share the same suffix. Nine successful
movement cases had 29,588 sampled loaded claw checks in total, maximum
residual 0.0000041 cm. The three refusal cases are separate.

| Case | Observed outcome |
| --- | --- |
| smooth | 336 cm, seven cycles. Sampled 15 cm windows at X offsets 0, 125, 321 averaged 27.4, 193.8, 51.2 cm/s. Peak tilt 2.08°. |
| turn | One target change during swing. Cycle endpoints moved from (3248,180) through (3291.83,199.57) and (3323.87,235.32) to (3376,362). One command serial, six cycles. |
| road | X=3200→4640, 45 cycles, all samples in native phase 0. |
| detour | 18 waypoints around the 240 cm block, 21 cycles, peak lateral offset 164.96 cm. |
| gap | All four feet crossed the 40 cm break; no loaded sample in the gap. |
| patch | Removed a narrow tile under the intended landing of slot 0 mid-swing; the accepted replacement was 8 cm away. Goal X=3296 reached. |
| replant | Removed the tile under loaded slot 4 during weight transfer. The body held position on three supports, replaced the lost contact 4 cm away and reached the wall goal at (3212,180,1429). |
| invert | Single floor→ceiling request via wall, three segments, 42.2 game seconds. |
| auto | A single target 60 cm higher selected a wall; four segments, 55.8 game seconds. |
| weak, loss, target | Weak attachment refused before movement. Floor removal and changing a fixed goal held the body, head mounts and 328 points from the event. |

v15c had replanted but stopped on the first substep of a small finishing
shift. v15d uses cubic easing for short body shifts and splits short final
ground remainders over two cycles. The v15d arch/load check is
`Saved/GaitArchParity_934c1d74d37245a9b0adb46c4d3f13d0.json`.

After installation, the **placed demonstration** in the main editor
advanced to X=4605.03, passing the 5 cm riser and narrowing. At the
test cutoff it was still moving with a valid stance and folded upper legs.
The existing driver named the receipt
`Saved/Drive14_road_5d216a5d8fef40cb8aa1ce9aa721f333.json` (1425 checked
contacts). The separately saved `BP_ObjectToSearch6` at X=6490 is beyond
this run. No map save was needed for the temporary scenarios.

### Earlier development run

`Saved/Walk15_<case>_8f8276823ae343079dba9a738add2ef5.json` (v15b):

* `smooth`: 336 cm in seven cycles under one command serial. First
  15 cm averaged 28 cm/s, 125–140 cm averaged 199 cm/s and the final
  15 cm averaged 56 cm/s (sampled crossing times). Peak lean 2.08°.
* `gap`: 40 cm of missing floor at X=3316–3356. Rear feet crossed
  from 3311 to 3359, front feet from approximately 3305 to 3359.
  849 loaded landmarks checked. No sampled support point in the gap.
* `detour`: a 32 × 52 × 240 cm block at X=3400, Y=180. The graph
  chose 18 waypoints. The body reached X=3640, Y=180 after 21 segments
  with 164.96 cm maximum lateral displacement, 2378 landmark checks.
* `invert`: a single ceiling request, intermediate wall selected by the
  planner, three segments and 9492 checks. `auto`: one automatic goal
  60 cm above the starting centre, four segments and 11887 checks.
* `patch`: removing a full-width strip invalidated both rear landing
  targets. The motion stopped. This was not a successful replacement.
