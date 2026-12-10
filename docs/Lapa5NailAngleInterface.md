# Углы nail_1..3 и управление из лапы — установлено 2026-12-05

## Последующая интеграция кольца: старые PIE receipts не покрывают её

В prototype rig установлены3 whole-claw offset corrections к общей P₀/R27;
лапа получила CalculateHeadRimGeometry/PublishHeadRimPose и общий interpolation
fraction. Новые nails публикуются вместе с n/d/mode материала после admission.
Голова имеет lazy ApplyRimMaterial и новый SCS material template. Старый
независимый Opening write удалён; eyelid override теперь legacy state, а не
authority кольца. Недопустимые targets (один открыт, два0) удерживают предыдущую
позу. См. `Lapa5RimIntegration.md` для точного installed/uncertified состояния.

BP/rig скомпилированы/сохранены, но **после этого tests/PIE не было**.
Ниже30/60/90 measurements относятся к ПРЕЖНЕЙ версии без этих rig corrections.
Existing editor MID всё ещё старый; runtime replacement branch не вызывали.

## Последующий разрешённый снимок позы30/60/90°

Пользователь выбрал «показать позу». Один новый PIE visual capture: существующая BeholderLeg_Demo/HeadModule, одна команда30/60/90, затем pause/eject для static screenshot. Before capture head angles30/60/90 и controls≈1/3,2/3,1 прочитаны. Снимок `Saved/Screenshots/Lapa5Nails_30_60_90_20261205.png`,1484x862/shaders0/view pie_ejected; non-realtime warning сохранён, realtime/preferences не менялись. Никаких material/visibility corrections ради кадра.

На снимке видны глаз/iris/pupil и3 когтя в различных положениях. Это текущий assembled prototype, НЕ подтверждение attachment-to-rim/P₀/нет пересечений/artistic acceptance. Остальные scene actors не скрывались. Камера направлена на actual current Sphere center с small oblique offset; это не reference orthographic measurement.

Own PIE stopped; камера восстановлена и readback matches (rotation modulo360); session удалена;4saved BP/rig/map hashes unchanged. Test values не сохранялись, level/assets не сохранялись/не компилировались. Receipt `Saved/NailAngleMigration_20261205/PoseScreenshot.json`; command1F502CC64511AF7F8D52A292309F185F/pose-read8E0C7D404BFA9CBEDDD14B93E2C63EA3/cleanup7C63FF684224075AB9877E8107319606. Дополнительных numerical сценариев/full suite нет.

## Последующая отдельная PIE проверка actual mesh bones: PASSED одна поза

Пользователь явно разрешил ОДНУ проверку костей mesh для30/60/90°. При PIEfalse начата своя PIE; один вызов SetHeadNailAngles(30,60,90), source initial transforms/axes прочитаны из текущего CR_Lapa5_Head (статические axis pins без source links). После32.66876596212387 игровых секунд bone-world getter переведён обратным current HeadMesh world transform в mesh-local. Expected positions/rotations вычислены по initial rig pose и Rodrigues/quaternion rotation вокруг Sphere center. Parent head motion исключена coordinate transfer; предполагается соответствие initial mesh/rig skeleton frames, не полный resolved-mapping audit.

Budgets заданы до чтения: position1e−3 model-cm, orientation0.01°, relative scale1e−5. Результаты:

|Bone|Команда|Измеренный orbit angle|Origin error model-cm|Orientation error°|Relative scale error|
|---|---:|---:|---:|---:|---:|
|Circle_004|30°|30.000002330782863°|4.295102002534106e−6|0|0|
|Circle_003|60°|60.000004205762664°|9.440048026977704e−6|1.7075472925031877e−6|0|
|Circle_005|90°|90.00000372864456°|6.849471686916379e−6|2.4148365394514667e−6|0|

Все3 прошли budgets. Head nail variables30/60/90 и rig controls≈1/3,2/3,1 подтверждены в том же read. Это фактические SkeletalMeshComponent bone transforms, **не только rig hierarchy или controls**; но НЕ свежий skin export/измерение всех вершин/видимость/GPU-WPO contact/closed-P₀-R27/коллизии/все кадры/все углы. Точность orientation distance около machine roundoff не трактовать как exact rotation proof.

Command1A122D814767BABA17E91EB031E0B259/read2F74987F49203F3B003A69928B65CA0C/cleanup3A3823C0497F918245A477B5E3F33C7E. Своя PIE остановлена/native state PIEfalse/simfalse; session удалена;5saved headBP/legBP/rig/SKM/map hashes unchanged. Test values не сохранялись, realtime/preferences не менялись, дополнительных сценариев/full suite не было. Receipt `Saved/NailAngleMigration_20261205/PIEMeshBoneDiagnostic.json`. Supersedes no-mesh-bone-measurement ниже только для этой sampled позы. Первую variable-only проверку не перезапускали/не суммировали в suite.

## Последующая отдельно разрешённая PIE проверка: одна команда PASSED

Пользователь явно разрешил один bounded scenario через scope question. При первоначально PIEfalse запущена своя PIE на Lvl_ThirdPerson, найден exact unique `BeholderLeg_Demo` игрового мира и его HeadModule child. Один вызов `SetHeadNailAngles(30,60,90)` execution3E746A7642615136B196B2A540A0BC6A. После14.667919635772705 игровых секунд read511DF6404D6D6E0E081271B6EEFC99A6:

- nail_1/2/3: **30.0/60.0/90.0°**;
- rig Claw0/1/2: **0.3333333432674408/0.6666666865348816/1.0**;
- compatible Claw0..2Position совпадают с controls;
- max angle readback error0°, control error1.9868214962137642e−8; predefined acceptance1e−4°/1e−6 выполнена.

Это успешная проверка command→lap updater→head angles→rig controls в одном sample после интерполяции, НЕ измерение реальных mesh bone углов/видимости/collision/P₀/стыка или всех кадров/tick-order. Независимые head demo values до команды≈89.7257° не перезаписали индивидуальные цели в момент final read. Нет промежуточного временного профиля, exhaustive testing или full suite.

Своя PIE остановлена native control и независимо подтверждены PIEfalse/simfalse/editor world. Session удалена;4 protected saved hashes (headBP/legBP/rig/map) не изменились от baseline до/после этой проверки. Тестовые значения не сохранялись. Receipt `Saved/NailAngleMigration_20261205/PIEAngleDiagnostic.json`, cleanupFD4647FC441D5771EC17E7BFD7698BAA. Не менялись realtime/CPU preferences. Supersedes «runtime не проверялся» ниже только для этой одной команды. Дальнейшие сценарии отдельно разрешать.

Изменены и сохранены через Unreal Editor только:

- `/Game/BeholderPrototype/BP_Lapa5_Head`;
- `/Game/BeholderPrototype/BP_BeholderLeg_Prototype`.

Оба Blueprint скомпилированы, final UpToDate/0 errors/0 warnings. Tests/PIE/runtime function calls/preview не запускались. Compilation может реконструировать editor instances; утверждение «нулевых editor side effects» не делается.

## Прямой интерфейс головы

Публичные float `nail_1`, `nail_2`, `nail_3`, категория `Nails | Degrees`, defaults0. Значения задаются в **градусах**, технический диапазон0–90. HeadRig OnPreForwardsSolve теперь только применяет:

`Claw0 = clamp(nail_1,0,90)/90`

`Claw1 = clamp(nail_2,0,90)/90`

`Claw2 = clamp(nail_3,0,90)/90`.

Существующий CR_Lapa5_Head сам переводит контрол0–1 в0–π/2. Его asset/оси/pivot/mesh не менялись; новые nail values не являются дополнительными углами поверх старого вращения.

Mapping callback OnPreInitialize сохранён.29 старых узлов автономного таймера/демо/интерполяции удалены из head EventGraph после переноса расчёта. Intermediate lint unreachable warnings устранены удалением именно перенесённой цепочки; final head graph14nodes/15links подтверждён read_graph_as_code.

## Где находится управляющая логика

`BP_BeholderLeg_Prototype.UpdateHeadControls(HeadActor, DeltaSeconds)` содержит расчёт Elapsed/common Opening/demo, eyelid interpolation+существующий scalar material Opening и индивидуальное сглаживание трёх углов. Вызывается Tick лапы для `HeadModule.ChildActor`; функция проверяет тип посредством impure Cast к BP_Lapa5_Head, failed cast не пишет в другой Actor.

Claw targets происходят из прежних Claw0..2Override/общего Opening, затем умножаются на90; current значения — nail_1..3. Скорость90/max(ClawTransitionSeconds,.01) градусов/сек. Совместимые Claw0..2Position продолжают обновляться в0–1 для прежних наблюдателей. State/settings и старые функции-команды головы сохранены; **вычислительный владелец теперь лапа**, не callback головы. Время обновления изменилось с HeadRig callback на Actor Tick лапы; runtime tick-order/скорость не проверены.

Новая функция лапы **SetHeadNailAngles(nail_1,nail_2,nail_3)** принимает градусы, ограничивает0–90 и направляет их в прежние SetHeadClawOpening с Amount=angle/90. Например, запрос(30,60,90) означает именно углы, не три коэффициента. Вызов в ходе установки НЕ выполнялся. Прежние SetHeadOpening/SetHeadClawOpening/SetHeadDemo/SetHeadEyelidOpening сохраняют свои сигнатуры0–1 и семантику хранения override; runtime compatibility не сертифицирована одной compilation.

**Режимы использования:** у standalone head можно задавать nail_1..3 непосредственно — собственной интерполяции/демо в голове больше нет. Если head принадлежит этой лапе, UpdateHeadControls обновляет nail values каждый Tick; постоянные команды надо задавать через интерфейс лапы, иначе запись угла напрямую может быть перезаписана её целями. Standalone старые SetEyeOpening/SetDemoMode теперь только меняют state: автономного updater больше нет по новому разделению ответственности.

## Границы изменения

- Нет установки shared-P₀/R27 retarget/point-derived lid material/конического перехода. Это другой ранее обсуждавшийся candidate; интерфейс углов его не делает реализованным.
- Не менялись skeletal mesh/rig/shell geometry/материалы/socket/SCS attachment/уровень. Последний известный old masked instance override не исправлялся.
- Управляющая функция установлена **в указанную spline-leg BP_BeholderLeg_Prototype**. Другие владельцы того же head class, включая отдельные telescopic/ownership prototypes, не мигрированы автоматически: они должны сами назначать nail angles либо отдельно получить updater. Нельзя считать их старое автономное head demo сохранённым.
- Не добавлялись runtime collision/closed-contact/one-open restriction или combat scheduling. Старые независимые команды сохранены; новая геометрическая модель не интегрирована этим переносом.
- Другие графы лапы не заменялись. В её EventGraph добавлен Tick→UpdateHeadControls (66nodes), функция61node; SetHeadNailAngles7nodes.

## Сохранность и ошибки установки

Сделаны saved-file before backups **перед mutation** в `Saved/NailAngleMigration_20261205/`: BP_Lapa5_Head.before.uasset и BP_BeholderLeg_Prototype.before.uasset. Это file copies для восстановления по отдельно согласованному scope, не другие imported assets. Receipt.json содержит final hashes/compile scope. Ничего автоматически не откатывалось.

Первый batch Tick wiring был отклонён ДО изменений: GetChildActor не UFUNCTION в доступном контракте. Применена подсказка сервера: external VariableGet ChildActor на ChildActorComponent. Исправленный batch применён успешно. Tests/dryRun/scenarios не выполнялись.

Saved hashes CR/SKM/shell/map после работы совпали с известными before observations. Compile/save выполнялись только для двух целевых BP; их собственные hashes закономерно изменились. No level save/PIE/realtime/preferences changes. Графы/переменные/сигнатуры прочитаны обратно; движение/внешний вид/математическая точность ещё не проверены.
