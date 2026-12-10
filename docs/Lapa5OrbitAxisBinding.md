# Оси дуг когтей: source-only привязка к historical calibration

## Последующее source-only уточнение numerical admission

В `propose_claw_orbits` добавлен явный keyword `axis_alignment_tolerance`, default **остаётся1e−12**. Результат сохраняет подписанные dot(axis_i,n₀) и выбранный допуск. Нет обнуленияz/проекции/смены знака/нормализации осей; unit-length gate1e−12 не менялся. Caller может отдельно выбрать numerical tolerance (диапазон0..1e−3), но никакая larger tolerance сейчас не установлена в runtime/config/материал. Например1e−6 вместил бы прочитанные z residuals при n₀+Z по одному alignment check; полная pipeline admission/контакт/GPU этим НЕ проверялись и не заявляются.

Геометрическая причина: общая Rodrigues matrix уже поддерживает любой unit axis через O. Идеальное вращение сохраняет расстояние до O независимо от dot(axis,n₀); в нуле матрица identity и target=P₀. Строгая перпендикулярность требуется, чтобы контакт шёл по меридиану (большой окружности) и угол поворота совпадал с polar opening. При принятом ненулевом alignment траектория становится малой окружностью на той же сфере. Это реальная численная погрешность направления, не доказательство точной великой окружности/экватора на90°. Другая форма орбиты не должна быть скрыта в отчёте.

Это исходное изменение после разрешённого read-only осмотра: **не импортировано/не выполнено/не протестировано**. Новых calls Unreal/rig solve/preview/тестов/asset edits нет. Предыдущие assertions «strict gate отказал бы» остаются верны для default1e−12. Такой механизм не выбирает калибровку P₀ и не разрешает arbitrary closed direction, не доказывает отсутствие иных пересечений дуг и не решает near-closed plane conditioning.

## Последующий разрешённый read-only осмотр текущего рига

Native editor-state read: `/Game/ThirdPerson/Lvl_ThirdPerson`, PIEfalse/simfalse/shaders0. Один Python inventory `3C7441F949D0831EB073CA85604AC7F9` прочитал asset graph/initial hierarchy и exact existing head components. Никаких validator/candidate/test imports, rig solve/update/pose edits/compile/save/PIE/spawn/material/camera changes. Отдельного Saved receipt этот read не писал; полный JSON в tool output.

`HeadRig.control_rig_class` = `/Game/BeholderPrototype/CR_Lapa5_Head.CR_Lapa5_Head_C`. Rotation0/1/2.Axis pin defaults совпадают с сохранёнными axisLocal. `Angle{i}.B=1.5707963267948966`, `Angle{i}.A` связан с GetClaw{i}.FloatValue, Rotation{i}.Angle — с Angle{i}.Result. Это чтение отдельных связей/констант, не полная валидация всех операций/фактического диапазона runtime controls.

AxisLocal, повёрнутые текущими INITIAL bone quaternions и переведённые rotation-only в Eyelid frame:

|Bone|x|y|z|
|---|---:|---:|---:|
|Circle_004|0.5017931337089574|−0.8649876594278926|−2.5552354121494147e−8|
|Circle_003|−0.9999999231074277|0.0003921544847453886|−2.0015829438335686e−8|
|Circle_005|0.4993105618947306|0.8664230853228504|3.920085472897128e−8|

Компоненты HeadRig/HeadMesh/Eyelid сейчас имеют одинаковую world rotation и translation≈(−240.00005,650.00003,350.00001), отличаются scale: rig/mesh≈0.0625 world (relative0.25), eyelid≈0.25 world(relative1). Relative rotations0. Это поддерживает identity ROTATION transfer для данного snapshot, но не identity POSITION transfer: длины rig→eyelid имеют scale0.25. World scale имеет малые axis-roundoff различия, так что exact uniform-scale/no-shear mathematical certification не заявляется. Положение world отличается от предыдущего landmark inventory; причина/время изменения не исследовались, старые world transforms не переиспользовать автоматически.

Sphere initial rig translation `(0,1.6101648725452833e−5,3.5762786865234375e−6)`, scale100. Initial translations claw bones около z100. Head Opening/EyelidPosition/Claw0..2Position0. Это INITIAL asset transforms и pose fields, не фактически вычисленные mesh landmarks/новая калибровка стыка.

### Обнаруженная граница нового source adapter

Текущие axes после quaternion roundoff имеют ненулевой z порядка1e−8. Поэтому при n₀=+Z строгий `1e−12` perpendicular gate в новом orbit candidate отказал бы этим данным. Candidate не запускался: это source comparison, не полученная runtime ошибка. Нельзя скрыто обнулить z, подменить current axes историческими axisRig(z0) или объявить всё точным. Нужно отдельное явное решение: numerical admission contract с сохранением measured axes (и общей формулой Rodrigues для слегка неперпендикулярных осей), либо настоящая согласованная перекалибровка осей. На этом шаге checks не ослаблялись/данные не исправлялись.

Прочитаны только `tools/calibrate_lapa5_head.py`, `tools/validate_lapa5_spherical.py`, `docs/Lapa5Head.md` и существующий `Saved/Lapa5_Head_Calibration.json`. Скрипты не импортированы/не запущены, current Unreal не читался, tests не выполнялись.

## Сохранённые значения, не новый замер

|Control / bone|axisRig x|axisRig y|axisRig z|
|---|---:|---:|---:|
|Claw0 / Circle_004|0.5017931517463812|−0.8649876489640955|0|
|Claw1 / Circle_003|−0.9999999231111883|0.000392144893525449|0|
|Claw2 / Circle_005|0.49931058317349053|0.866423073060124|0|

Это исторический report с `motion=sphere_center`; source script выбирает ось по внешнему базовому ребру, но pivot задаёт в центре Sphere. Он учитывает FBX Y reflection, обнуляет z export noise и выбирает знак оси. Эти действия уже произошли при записи отчёта: нельзя повторно отразитьY/сменить знак/обнулить координаты под видом чтения. Они не являются новой калибровкой кромки R27.

`axisLocal` из того же JSON — другая система координат, отдельная для каждой начальной bone rotation. Сохранённый rig использует её в `Rotation{i}.Axis`; переход обратно в rig frame требует initial bone rotation, а не обычной перестановки координат. Исторический validator описывает эту проверку, но на данном шаге он НЕ запускался. Поворот детали вокруг собственного основания не восстанавливается.

## Новый исходный adapter, без исполнения

В `tools/lapa5_claw_orbit_candidate.py` добавлен `axes_from_rig_calibration(rows, rig_to_eyelid_rotation)`. Читает именно axisRig, принимает только3 известных/уникальных bones и motion sphere_center, возвращает оси в фиксированном порядке Claw0/1/2. Требует явную row-major proper rotation matrix3x3, проверяет unit/orthogonal/right-handed contract; не нормализует/не меняет знак/не угадывает identity. Модуль не импортирован/не выполнен/не протестирован.

Позиционный transfer sphere center/closed contacts выполняется отдельно. На направление нельзя накладывать translation, bone scale100 или head scale0.25. Данный adapter предполагает связь frame через rotation + translation + uniform positive scale. Если фактический relative transform содержит nonuniform scale/shear/reflection, caller должен отказаться: одной rotation matrix недостаточно. Adapter не может обнаружить scale, который caller ему не передал.

Rig/HeadMesh/Eyelid relative orientations исторически согласованы, но identity rig→eyelid на текущем instance не заверяется сохранённым JSON. Для будущего подключения требуется отдельно согласованное read-only чтение актуальных transforms и фактических `Rotation{i}.Axis`/initial bone rotations. HeadModule Roll−90° относится к внешней посадке навершия на лапе; его не добавлять повторно к локальным axisRig, если оба frame уже принадлежат одному навершию.

## Открытые границы

Перед использованием в propose_claw_orbits все transformed axes должны пройти проверку perpendicular к calibrated n₀. Чтение historical axes не доказывает общую P₀ реальных mesh contacts, сохранение styk/thickness/отсутствие collisions. Оси разные, а не три одинаковые localX; их численные значения не заменять идеализированными симметричными120° без отдельной перекалибровки. Установка в rig/material, runtime data publication и новый preview не выполнялись. Старые тесты6/6 новые adapter/orbit функции не покрывают.
