# Калибровка входных attachment points: source-only аудит

## Последующее разрешённое чтение текущих mesh transforms + fixture

Read `0E8BF5C245859C0759E33CB34FD67BDD`, native state PIEfalse/simfalse/shaders0. Exact existing head найден, bone indices Sphere/3 claws проверены до getters. Pose fields Opening/EyelidPosition/Claw0..2Position0 до/после чтения. Ни solve/refresh/pose setter, ни validators/tests/candidate modules не выполнялись. Editor Python не писал файлов/ассетов; полный JSON в tool output.

Текущие bone-world transforms применены к **старым4 fixture vertices** каждого когтя и переведены в Eyelid local. SHA256 fixture прежний `ddcd7e880b7195a876b904f4c4bf79bd418989579f56da2f0acbb0afe543ffe5`. Sphere center eyelid-local≈`(−8.23e−14,4.02541236e−6,3.67e−13)`.

|Bone / исторический fixture index|Current candidate x|y|z|Radius от current Sphere center|
|---|---:|---:|---:|---:|
|Circle_004 /2|−0.05049339533138338|0.014212281001198378|25.00000190287247|25.00005693195733|
|Circle_003 /0|−0.0009323705403059604|−0.005687137174057766|25.00000000011146|25.000000665284013|
|Circle_005 /3|0.013433941794497488|0.013284787181886332|25.000001909520726|25.0000090465073|

Bone origins по-прежнему около(0,0,25) в Eyelid local, но fixture contact offsets различны. Current world origin≈(−240,650,350), mesh scale≈0.0625, eyelid≈0.25; одинаковые rotations. Поэтому текущие локальные contact radii практически согласуются со старым inventory несмотря на другое world положение. Не утверждается причина/время изменения world позы.

Результат поддерживает необходимость единой closed-P₀ перекалибровки кандидатов, а не объявление origins готовыми landmarks. Номинальный наружный R27 остаётся примерно на2cm выше по радиусу; **новая общая P₀/rig correction не вычислялась и не применялась этим чтением**. При выборе n₀≈local+Z target должен учитываться относительно current Sphere center, не автоматически local zero. Нулевые pose fields не доказывают fresh evaluated mesh bones; текущие bone getters могли читать retained pose. Это не новый export реальной skin geometry/GPU-WPO seam measurement, не разрешение на новый solve/preview/asset changes.

## Последующий разрешённый read-only замер текущей позы

Editor read isPIEActivefalse/isSimulatingfalse. Один Python read `2D5EAADA437BA7FA272F6492AD489EFE` прочитал текущие mesh bone transforms, Sphere center/lid transform/static mesh asset bounds и преобразовал4 vertices каждого когтя из существующей fixture в eyelid-local. НЕ выполнялся новый export actual mesh/GPU WPO и не импортировались диагностические модули. Текущие Opening/EyelidPosition/Claw0..2Position0, source center≈(0,0,0) в eyelid-local.

|Bone|Nearest-center fixture index (0-based)|Radius eyelid-local cm|До nominal inner26 / outer27 cm|
|---|---|---|---|
|Circle_004|2|25.0000569326204|0.9999431 /1.9999431|
|Circle_003|0|25.000000665323043|0.9999993 /1.9999993|
|Circle_005|3|25.000009047111078|0.9999910 /1.9999910|

Receipt `Saved/Lapa5AttachmentInventory_052e32c143d7431c84fba7bc371d6ec3.json` содержит все transformed vertices,origin candidates,bounds,fixture hash. Эти gaps — **разность радиусов**, не измеренное ближайшее расстояние до видимой WPO-кромки. 26/27 — nominal generator surfaces, bounds не подтверждают rendered seam. Выбранные ближайшие вершины — кандидаты прежней геометрии, не утверждённые новые точки крепления к веку.

Таким образом историческое radial mismatch подтверждено в current transform+fixture inventory; нельзя устранить его одной плоскостью. Никаких point projection/pose/material/rig edits, spawn/solve/compile/PIE/asset saves. Отчёт в Saved записан как согласованная инвентаризация. Новая calibration manifest/постоянное исправление ещё не выполнены.

## Решение пользователя: крепление К ВЕКУ

На развилку поверхности пользователь ответил «к веку». Поэтому исторические точки на радиусе самого глаза≈25 не являются готовыми контактными landmarks новой реализации. Целевая геометрия — стык основания когтя с кромкой объёмной оболочки века; её сферическая поверхность должна быть согласована с радиусом attachment points. Точное положение стыка по толщине rim ещё не измерено; ответ не считать указанием выбрать outer27/inner26/mid26.5 автоматически.

Зависимость пользователя сохраняется: точки крепления задают плоскость, пересечение плоскости с согласованной сферической поверхностью века — круговую кромку. При толщине26–27 получаются две границы обода; contact landmark должен иметь явно выбранный radius/offset по реальной геометрии стыка, а не допуск на целые сантиметры. Веко продолжает охватывать глаз, но контактная сфера когтей не обязана совпадать с поверхностью самого глазного яблока.

Следующая source-only задача — спецификация нового landmark/стыка и candidate calibration manifest без изменения оригинальной ЛАПА5; фактическая editor-калибровка/просмотр потребуют отдельного разрешения. Старую orbit radius/pivots не менять и не проецировать старые vertices на новый radius под видом чтения. Существующие7/7 проверяют математику окружности, НЕ эту калибровку. На шаге решения никаких editor calls/tests/asset edits.

После7/7 plane-model tests прочитаны только исходники/документы/fixture, без импорта модулей, численных сценариев или Unreal calls.

## Имеющиеся данные

- `tools/calibrate_lapa5_head.py:44–46`: исторический contact выбирался как вершина когтя с минимальным расстоянием до центра Sphere; tip — максимальная. Это не origin кости и не midpoint внешнего базового ребра. Скрипт калибровки не переисполнялся.
- `tools/fixtures/lapa5_claw_vertices.json`:4 уникальные bone-local вершины для Circle_004/003/005, source provenance описана в fixture. Координаты подвержены исходному bone scale; нельзя принять их за head-local/world без трансформации.
- `tools/lapa5_geometry.py`: fixture vertices преобразуются текущим skeletal mesh bone-world transform. Использовать один фактически обновлённый mesh snapshot для всех3 landmarks; прошлые диагностики показывают, что rig controls/bones могут уже измениться, когда mesh ещё в старой позе.
- `docs/Lapa5Head.md:44,64,73`: модельная сфера radius≈100 до HeadMesh scale0.25, contact радиусы≈100.00023/100.00000/100.00004 в model space. Значит, около25 в head-local, до дополнительного actor scale. Это исторические данные, не новое измерение fixture/текущего GPU.
- `tools/generate_lapa5_lid.py`: наружная/внутренняя поверхности оболочки27/26 в head-local. Это другая радиальная поверхность, не R25. Ошибка2см не может трактоваться как float tolerance1e-6.

## Следствия для модели «точки → плоскость → кромка»

До внедрения нужно выбрать **точную контактную поверхность/landmarks**. Подставить R27 и имеющиеся points наR25 нельзя: evaluator обязан отказаться, а не скрыто спроецировать их. Взять R25 тоже не решает визуальный контакт с текущей оболочкой R26–27. Одна плоскость пересекает разные концентрические сферы разными окружностями; её совпадение само по себе не совмещает contact points с наружным rim.

Возможные решения, ещё НЕ выбранные пользователем:

1. Сохранить контакт когтей на поверхности самого глаза и согласовать оболочку/её внутреннюю контактную поверхность с ней. Нужны геометрические изменения толщины/стыка, не слепая смена R в формуле.
2. Крепить когти к наружной поверхности века; тогда заново определить реальные bone-local attachment landmarks и кинематику, соответствующие этому радиусу, либо явно сместить геометрию. Это не «просто нормализовать» старые точки и не разрешение автоматически поменять orbit radius.

Точное художественное место крепления новой спецификации ещё не подтверждено fixture; исторический nearest-center contact только кандидат. Не выбирать индекс вершины по минимальному LOCAL norm: для расстояния до Sphere нужен согласованный initial transform/center, учитывающий bone origin/scale.

## Следующий scoped шаг

Сначала согласовать поверхность крепления и видимый стык с толщиной века. Затем подготовить явную calibration manifest: bone/landmark local/sphere center+radius/common frame/provenance, без самовольной projection. Нулевое/почти нулевое раскрытие и orientation-side continuity отдельно остаются открытыми. На этом шаге manifest/asssets/shader/rig не менялись; текущий прототип не считается принятой реализацией крепления.
