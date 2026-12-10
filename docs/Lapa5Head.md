# Навершие из ЛАПА5

Source-only продолжение: выведено `T_i=P₀+A_i(t_i−c_i)` — сведение креплений
в P₀ не гарантирует совпадение кончиков. Подготовлен неподключённый
`tools/lapa5_closed_tip_review.py` с отдельными contact/tip/axis/height metrics,
без default tolerance; НЕ импортирован/запущен/проверен. Никаких новых UE/PIE
или asset edits. `Lapa5ClosedTipReview.md`.

Последняя отдельно разрешённая визуальная проверка закрытия: ONE PIE/ONE
0/0/0/TWO saved PNG фронт+профиль. Углы0/mode2 подтверждены; видимого
отверстия глаза нет, бежевая форма имеет пирамидальный силуэт. Точное
совпадение трёх кончиков и полный стык не доказаны; в профиле у основания
тёмная линия неопределённого происхождения. `Lapa5ClosedViewsDiagnostic.md`.
Своя PIE stopped/camera restored+readback/module removed/6hashes unchanged.

Последующая отдельно разрешённая slowed4s closing PIE:18samples,
11intermediate/modes0+1 (2tapered), maxplane2.71e−6cm/radius1.394e−6cm,
finalP₀5.029e−9cm/angles0/0/0, sampled contacts PASSED1e−3cm. Original duration
restored+readback до Stop, callbackremoved/PIEstopped/modulesremoved/6hashes
unchanged. Не continuous/GPU/wholebase/collision/исходная скорость certification.
`Lapa5RimClosingDiagnostic.md`.

Последующий ONE разрешённый closing transition30/60/90→0/0/0:
6samples, **лишь1 промежуточный в mode1**, остальные closedmode2. Sampled
contacts PASSED1e−3cm: maxplane1.431e−6cm/radius1.357e−7cm/finalP₀5.029e−9cm;
final0/0/0, sharedfraction spread0 в samples. НЕ доказательство всей
траектории/всех frames/GPU стыка. Callback removed/ownPIEstopped/modulesremoved/
6hashes unchanged/no screenshots/settings/asset edits. `Lapa5RimClosingDiagnostic.md`.

Уточнение ориентации: пользователь выбрал **вариант2 — фиксированная
радиальная плоскость когтя, без дополнительного скручивания вокруг радиуса
вслед за наклоном кольца**. Непараллельность поперечного ребра когтя и
касательной наклонённого кольца сама по себе не ошибка. Контакт/органический
стык всё ещё обязательны и не сертифицированы для всей ширины основания.
Текущий риг по этой причине не менялся; `Lapa5ClawTwistDiagnostic.md`.

Последующая ONE разрешённая numerical PIE twist-проверка30/60/90:
лишнее скручивание actual mesh bones вокруг contact radial ≤1.814e−6°,
общая orientation error≤0.00109716° при бюджете0.01° — PASSED sample.
НЕ проверка исходной художественной ориентации/всех кадров/skin faces;
постоянный неправильный initial разворот не исключён. Риг не менялся.
Своя PIE stopped/session removed/6hashes unchanged, no screenshots/settings.
`Lapa5ClawTwistDiagnostic.md`.

НОВЕЙШЕЕ: отдельно разрешённая PIE30/60/90 + inspect.describe_view labels/
5pixel points показала ЧИСТЫЙ глаз/iris/pupil/наклонённую апертуру, без прежней
central beige детали; все5point owners BP_Lapa5_Head9. Геометрию/visibility не
меняли. Duplicate-head hypothesis НЕ подтверждена; различие capture refresh
paths требует расследования, постоянное исправление НЕ заявлено. Своя PIE
stopped/camera restored/session removed/5saved hashes unchanged.
`Lapa5OcclusionDiagnostic.md` / Saved/Lapa5PixelOwner_53547c786f5c4d0c93ceb50ddfbf8d08/Receipt.json.

Последняя отдельно разрешённая ONE PIE/TWO captures: все4mesh головы скрыты —
красная сфера/central beige деталь ОСТАЛИСЬ; только SKM_Tenticle лапы скрыт —
они также ОСТАЛИСЬ. Exact remaining primitive/owner ещё неизвестен, нет
оснований удалять голову/лапу или объявлять bridge/world ghost причиной.
Кадры Lapa5Owner_f6be9a22_{head_hidden,leg_hidden}.png показаны. Visibility5
restored/PIE stopped/camera restored/session removed/7hashes unchanged.
`Lapa5OcclusionDiagnostic.md` — детали. Рабочие ассеты не менялись.

НОВЕЙШАЯ visibility-диагностика (ONE разрешённая PIE,30/60/90,3снимка):
при HeadMeshhidden три когтя исчезают, но central beige деталь остаётся;
при Eyelidhidden красная поверхность тоже остаётся. Конкретный occluder/owner
ещё НЕ установлен; нельзя считать перекрытие исправленным или обвинять одну
только новую оболочку. Visibility restored→own PIE stopped→camera restored/
7saved hashes unchanged. `Lapa5OcclusionDiagnostic.md`.

Последующее продолжение без tests/PIE: исправлена normal-only ветка нового
материала (vertex-radius check не применим к interpolated pixel position).
Новый pixel helper compiled/saved, WPO source/rig/BP/mesh не менялись. Прежние
снимки предшествуют поправке; визуальное перекрытие пока НЕ объяснено/не принято.
См. `Lapa5RimNormalAudit.md`.

ПОСЛЕДУЮЩАЯ отдельная PIE нового кольца: numeric readback30/60/90 и0/0/0
PASSED; actual runtime MID новый, max plane residual1.72e−6cm, closed shared
P₀ residual5.03e−9cm. Это mesh-bone→fixture landmarks, не свежие GPU vertices.
**Визуально НЕ принято:** на открытом кадре глаз/кромка перекрыты геометрией,
closed capture не доказывает покрытие со всех сторон. Mode1 отдельно не
измерялся. Своя PIE остановлена/camera restored/session removed/9hashes
unchanged. См. `Lapa5RimPIEDiagnostic.md`. Ниже no-runtime статусы исторические.

НОВЕЙШЕЕ: prototype rim integration **установлена/скомпилирована/сохранена, НЕ
runtime-проверена**. Rig получил3 whole-claw offset corrections к общей P₀/R27;
лапа CalculateHeadRimGeometry→PublishHeadRimPose/shared interpolation; голова
ApplyRimMaterial и новый SCS template M_Lapa5_RimTransition. Прежний Opening
write в material удалён. Actual editor component ВСЁ ЕЩЁ использует старый MID;
runtime lazy replacement не исполняли. Old PIE receipts предшествуют этим
правкам; фактический стык/полное закрытие не подтверждены. `Lapa5RimIntegration.md`.

Текущий промежуточный этап исправления кольца: свежие backups и новый
`M_Lapa5_RimTransition` созданы, native compiled/saved без ошибок. Материал
пока **не назначен**; R27/plane host/rig/BP integration ещё не установлены,
старый независимый Opening не исправлен. Без tests/PIE.
См. `Lapa5RimIntegration.md`.

Дополнительно отдельно разрешённая actual-mesh-bone PIE поза30/60/90° **PASSED**: измеренные spherical orbit angles≈30.0000023/60.0000042/90.0000037°, max origin error9.44e−6 model-cm, orientation2.415e−6°, relative scale error0. Своя PIE остановлена,5saved hashes unchanged/no test values saved. `Lapa5NailAngleInterface.md` / `Saved/NailAngleMigration_20261205/PIEMeshBoneDiagnostic.json`. Не проверка всех углов/skin vertices/P₀/стыка века/collision.

Последующая отдельная PIE проверка нового интерфейса **PASSED для одной команды**: лапа SetHeadNailAngles(30,60,90) → head angles30/60/90° → rig controls≈1/3,2/3,1 после интерполяции. Своя PIE остановлена/подтверждена,4saved hashes unchanged, тестовые значения не сохранены. `Lapa5NailAngleInterface.md` / `Saved/NailAngleMigration_20261205/PIEAngleDiagnostic.json`. Не mesh-angular/contact/P₀/collision/все кадры; другие tests не запускались.

## Установленное изменение 2026-12-05: углы и владелец управления

Публичные `nail_1`, `nail_2`, `nail_3` в BP_Lapa5_Head теперь задают углы0–90° напрямую: callback головы передаёт clamp(angle)/90 в прежние Claw0..2 controls. Расчёт времени/демо/интерполяции/старого scalar века перенесён в **BP_BeholderLeg_Prototype.UpdateHeadControls**, вызов Tick лапы; добавлен **SetHeadNailAngles** с3 градусными входами. Head state/старые setters сохранены для совместимости, но standalone head больше не исполняет автономную интерполяцию/демо. Другие владельцы head class не мигрированы автоматически.

Оба BP compiled/saved UpToDate/0errors/0warnings, графы прочитаны обратно. **Без tests/PIE/runtime calls**. Это изменение интерфейса/разделения логики, НЕ установка shared-P₀/R27/plane-lid correction. `Lapa5NailAngleInterface.md` — текущий контракт и ограничения; ниже historical поведение standalone/head callback superseded. Saved backups/receipt: `Saved/NailAngleMigration_20261205/`.

## Текущая установленная версия и новая система креплений

Этот раздел имеет приоритет над историческими статусами ниже. «Установлено» НЕ означает принятую реализацию новых требований к контакту когтей с кромкой.

|Часть|Установленный прототип|Новая разработка|
|---|---|---|
|Blueprint|`/Game/BeholderPrototype/BP_Lapa5_Head`|Не заменялся|
|Skeletal mesh / rig|`SKM_Lapa5_Head` / `CR_Lapa5_Head`, сферическое движение0–90°|Shared-P₀/R27 retarget только расчётный candidate, не установлен|
|Оболочка|`SM_Lapa5_EyelidShell`, nominal inner26/outer27 в eyelid-local|Новая mesh topology не устанавливалась|
|Mesh slot material|`M_Lapa5_EyelidGeometry`, scalar Opening|Не является point-derived plane implementation|
|Фактический material override последнего осмотренного head instance|`MID_M_EyeLid_Prototype_0`, parent `M_EyeLid_Prototype`, masked|Не исправлялся; наличие geometric material в mesh slot не отменяет override|
|Отдельный preview material|`M_Lapa5_AttachmentPlane_Preview` создан/скомпилирован/сохранён|Назначался только удалённой temporary shell, не рабочей голове|

**Целевая геометрия пользователя:** основания прикреплены к кромке века;3 точки задают плоскость и круговую кромку. Когти следуют своим дугам0–90°; closed endpoint один, общая откалиброванная P₀. При закрытии отверстия нет, открепление не требуется. Поза «один коготь открыт, два закрыты» исключена. Историческая независимая scalar eyelid override interface ниже — установленный старый интерфейс, не готовое соблюдение новой контактной зависимости.

Наблюдения: candidate fixture contacts≈R25, outer rim candidateR27; рассчитаны3 whole-claw переноса к P₀≈local(0,0,27), но НЕ применены. Origins костей не заменяют mesh landmarks. Последние чтения `HeadRig.ControlRig=None` относятся к существующему экземпляру; это не утверждение, что rig class отсутствует или прототип не может запускаться. На отдельном initialized owned component `bIsAdditive=False`, после чтения он удалён.

Проверено визуально только на isolated shell: open/closed,2ракурса; closed без видимого aperture на этих снимках, weak side surface line остаётся. Это НЕ assembled head/claw contact/continuous closure/collision acceptance. `tools/shaders/lapa5_lid_transition_candidate.hlsl` с tapered переходом — отдельный uncompiled/uninstalled draft; конус не считать художественно принятым пользователем.

Последний diagnostic actual target→mesh не выполнен: realtime request удержан `Background Process`, false восстановлен. Не создавать новую копию/не включать realtime/не менять CPU throttle/не устанавливать rig автоматически. Пользовательское ограничение «без тестов» сохраняется кроме отдельно согласованных ограниченных numerical/diagnostic scopes; прошлые результаты не покрывают новые source adapters.

Сводка реализации: `Lapa5SharedPoleCalculation.md` (что реально вычислено), `Lapa5RigParentBinding.md` (source/instance reads, transfer/shear blockers), `Lapa5ClosureTransitionCandidate.md` (неподключённые math/shader candidates), `Lapa5AttachmentPlaneShaderDraft.md` (material creation/static preview). Никаких новых editor calls/asset edits этим документированием нет.

Актуальный выбор формы: пользователь выбрал круговой край/один параметр открытия; трёхточечные материалы ниже — исторический эксперимент, не основная замена. `Lapa5CircularEyelidDecision.md` / `Lapa5CircularEyelidInventory.md`: существующий scalar shader соответствует форме по исходникам; live assignment/Blueprint сейчас повторно не проверялись, никаких установок/изменений рига не выполнено.

Новый материал просмотрен ТОЛЬКО на отдельной временной оболочке в4 статических позах, затем preview удалён: `Lapa5ThreePointVisualPreview.md`. Реакция отверстия видна, asymmetric край угловатый; не художественная приёмка/проверка глаза-когтей. Существующие головы/риг не менялись;9 file hashes unchanged/camera restored/no level save. Следующие previews отдельно разрешать.

Отдельный трёхточечный материал `/Game/BeholderPrototype/Materials/M_Lapa5_EyelidThreePoint_Prototype` по отдельному разрешению создан/скомпилирован/сохранён (13 nodes, compileErrors=[]), **никуда не назначен**, referencers[]. `Lapa5ThreePointMaterialCompilation.md` содержит receipts/границы. Текущие mesh/BP/rig/старый scalar материал неизменны по saved hashes; визуальная/GPU numeric проверка нового материала не выполнялась. Builder не переисполнять.

Трёхточечный source-only shader-кандидат: `Lapa5ThreePointShaderDraft.md`, `tools/shaders/lapa5_lid_three_point.hlsl`. НЕ установлен/не компилировался/не проверен на GPU. Текущий односкалярный материал и сферический риг не менялись; математические12/12 не означают visual/shader acceptance.

Новый независимый source-only шаг: `Lapa5ThreePointEyelidPlan.md` и неподключённый `tools/lapa5_eyelid_aperture.py` предлагают три anchor-положения края века. НЕ запущено/не проверено; текущие mesh/material/rig/BP и центр вращения когтей не изменены. Несимметричный край — техническое предложение, не принятая художественная форма/боевой удар.

## Что подключено

Навершие также используется отдельным телескопическим образцом с малым ограниченным изгибом: его `HeadModule` прикреплён к `Sleeve09` с Pitch −90°, смещением +20 по X и масштабом 1.3 (увеличение на 30%), **не к EyeTip**. Эта схема не меняет размер головы и описанную ниже привязку сплайновой лапы. Посадка и проверки: `BeholderTelescopicPrototype.md`.

- `Content/BeholderPrototype/BP_Lapa5_Head.uasset` — отдельное навершие, созданное на основе интерфейса прежнего прототипа глаза.
- `SKM_Lapa5_Head`, `SKEL_Lapa5_Head` — отдельные копии пользовательских меша и скелета `ЛАПА5`; оригиналы не менялись.
- `CR_Lapa5_Head` — риг трёх когтей. Вместо старых конусов используется настоящая геометрия ЛАПА5; её сфера заменяет временное глазное яблоко. Радужка и зрачок сохранены из прототипа глаза; веко заменено отдельной объёмной оболочкой.
- `BP_BeholderLeg_Prototype.HeadModule` — ChildActorComponent с классом `BP_Lapa5_Head`, родитель `SKM_Tenticle`, сокет **EyeTip**. Сокет задан в SCS_Node.AttachToName, а не только полем шаблона компонента, поэтому привязка сохраняется после реконструкции Blueprint.
- Относительный Roll навершия **−90°** направляет его локальную +Z вдоль конца лапы. Roll +90° направлял глаз назад и исправлен.

На карте используйте существующий **BeholderLeg_Demo**. У него включён `bHeadDemo`: при Play навершие повторяет открытие/закрытие с периодом **4 с** и следует за изгибом лапы. Выключите `bHeadDemo` до Play, чтобы вместо цикла использовать `InitialHeadOpening` (по умолчанию 1). В классе лапы `bHeadDemo=false`: автоматическая демонстрация включена только у тестового экземпляра. Старый `BeholderEye_Demo` оставлен как отдельный сравнительный прототип.

## Управление

У Blueprint лапы:

- `InitialHeadOpening` — раскрытие при BeginPlay, 0–1.
- `SetHeadOpening(Amount)` — плавное общее раскрытие/закрытие.
- `SetHeadClawOpening(ClawIndex, Amount)` — коготь 0–2, значение 0–1; отрицательное значение возвращает его к общему раскрытию.
- `SetHeadEyelidOpening(Amount)` — независимое положение только века, 0–1; любое отрицательное значение возвращает к общему раскрытию. Команда не меняет когти и не выключает демо.
- `SetHeadDemo(Enabled, PeriodSeconds)` — включить/отключить цикл. Включение начинает фазу заново и сбрасывает индивидуальные переопределения когтей; текущие позы не телепортируются. Период ограничен снизу 0.1 с.
- `bHeadDemo`, `HeadDemoCycleSeconds` — настройки запуска при BeginPlay, меняются у экземпляра до Play. Для переключения уже работающего экземпляра используется `SetHeadDemo`.

У самостоятельного `BP_Lapa5_Head` сохранены `SetEyeOpening`, `SetClawOpening`, `TransitionSeconds`, `TargetOpening`, `bAutoDemo` и `CycleSeconds`; исходный контракт описан в `BeholderPrototype.md`. Добавлен `SetDemoMode(Enabled, PeriodSeconds)`. Ручной `SetEyeOpening` / `SetHeadOpening` отключает автоматический цикл; `SetClawOpening` меняет только один коготь, не отключая демонстрацию остальных.

Теперь индивидуальные положения тоже **интерполируются**: `ClawTransitionSeconds` задаёт время полного перехода 0→1 (по умолчанию **0.4 с**, снизу ограничено 0.01 с). Внутренние `Claw0Position..Claw2Position` обновляются через `FInterpTo_Constant` с DeltaSeconds, затем передаются контролам рига. Переключение на независимое управление, возврат отрицательным Amount и смена команды в движении не вызывают скачка позы. Это управление позой, не боевой удар с запретом отмены.

Включение демо запоминает `DemoStartTime`; фаза вычисляется от момента включения, а не от запуска всего уровня. Плавный цикл использует косинус, без отдельной выдержки на концах. При слишком коротком периоде ограничения скорости могут не позволить достичь крайних поз.

Новая согласованная кинематика: когти перемещаются по сферическим дугам как жёсткие детали **вокруг центра глаза**, сохраняя расстояние основания до центра и угол к местному радиусу. Они больше не откидываются вокруг края основания. Технический ход прототипа — 0–90° вокруг центра; это не изменение наклона когтя относительно радиуса. Окончательный диапазон ещё подлежит приёмке.

В скелетном компоненте и HeadRig одинаковый относительный масштаб 0.25. Исходная сфера имеет радиус около 100 см, поэтому в пространстве навершия он становится 25 см. Масштаб экземпляра лапы применяется дополнительно. `EyeTip.RelativeScale=0.01` компенсирует масштаб 100 импортированной конечной кости. Не компенсировать его второй раз на HeadModule.

## Как настроен риг

Проверка весов ASCII FBX показала:

- `Sphere`: 559 вершин;
- `Circle_004`, `Circle_003`, `Circle_005`: по 8 экспортированных вершин, вес 1; именно они двигают три когтя;
- родительские `Bone_001..003` сами не имеют весов вершин.

Когти не вращаются общей локальной осью X: это выворачивало модель. Для каждого два внешних базовых угла треугольного когтя определяют направление оси его радиальной плоскости, **но не точку вращения**. Общая точка вращения — начальное глобальное положение кости `Sphere` (около `(0,0,0)` в пространстве модели). Калибровка учитывает отражённую Y при экспорте FBX и исходный глобальный трансформ каждой кости с масштабом 100.

Три float-контрола `Claw0..2` получают значения 0–1 перед Forwards Solve. Риг переводит их в орбитальный угол 0–π/2 и вычисляет локальное смещение трансформа:

```text
pivotLocal = InitialBoneTransform.inverse_transform_location(SphereCenter)
rotation = Quaternion(axisLocal, ClawOpening * π/2)
translation = pivotLocal - rotation.rotate(pivotLocal)
```

Основание скользит по сфере вместо удержания прежнего ребра на месте. Контрольная точка основания — исходная вершина когтя, ближайшая к центру сферы (её радиус около 100 см до масштаба HeadMesh). Вектор к кончику вращается вместе с этим радиусом, поэтому взаимный угол сохраняется. Offset Transform применяется с весом 1; `bResetTransformBeforeTick=true` предотвращает накопление вращения. Форма и размеры исходных треугольных когтей сохранены, ремоделинг не выполнялся.

Прежние значения pivot на середине ребра намеренно заменены: у текущих костей локальный центр сферы примерно `(0,-0.7071,-0.7071)`, а не `(0.43,0,0)`. Нельзя вернуть старую калибровку ребра, сохранив новую концепцию.

## Выполненные проверки

- В Play получены текущие и начальные трансформы всех трёх костей в положениях 0, 0.25, 0.5, 0.75 и 1 (15 измерений). Из них вычислены положение основания, его расстояние до центра, угол между радиусом и направлением к кончику, длина когтя.
- Максимальный дрейф радиуса относительно закрытой позы — меньше `0.000009` см пространства модели; изменение угла к радиусу — меньше `0.000003°`. Это численная погрешность измерений трансформов, не оценка точности физики.
- Длина контрольного вектора основания–кончик сохранялась с погрешностью меньше `0.000000000001` см. Локальный центр вращения оставался в центре сферы с погрешностью меньше `0.00001` см пространства модели.
- Контрольные радиусы трёх оснований около `100.00023`, `100.00000`, `100.00004` см до масштабирования. Точки переместились от переднего полюса к экватору, вместо откидывания вокруг неподвижного края.
- Независимые команды через лапу с Amount `[0,1,0.5]` дали значения контролов `[0,1,0.5]`.
- Визуально проверены новые положения 0.5 и 1; глаз остаётся видимым при раскрытии. Закрытая поза совпадает с исходной пирамидой. Это не исчерпывающая проверка всех столкновений кожи/когтей.
- Привязка к EyeTip, масштаб и наследование поворота не изменялись; независимого поворота глазного яблока нет.
- Графы и риг компилируются. Play остановлен; тестовые команды не записаны в экземпляры редактора.

После добавления индивидуальной интерполяции и циклического демо дополнительно проверено в Play:

- Сохранённый BeholderLeg_Demo запускается с `bAutoDemo=true`, `CycleSeconds=4`. При `Elapsed=1.279685` получены `Opening=Claw0Position=Claw1Position=Claw2Position=0.712666`; при `Elapsed=17.653797` — `0.927870`, в соответствии с периодическим сигналом.
- Ручной `SetHeadOpening(1)` выключил `bAutoDemo` и довёл три положения до 1.
- После `SetHeadClawOpening(0,0)` первое измерение дало `Claw0Position=0.876454`, затем 0; глаз и остальные когти оставались в 1. Значит, команда не телепортировала коготь в конец хода.
- Возврат `SetHeadClawOpening(0,-1)` дал промежуточное `Claw0Position=0.064440` при цели 1, сохранив оба других когтя в 1.
- Включение `SetHeadDemo(true,4)` сбросило все три Override в −1, установило `bAutoDemo=true` и начало новую фазу (`Elapsed=0.036285` после команды).
- Сферический риг не изменялся: `validate_lapa5_spherical.py` снова прошёл все проверки. После Stop сохранены только настройки демо-экземпляра, не тестовые команды Play.

Актуальные скриншоты: `Saved/Screenshots/Lapa5_Spherical_Open.png` и `Lapa5_Spherical_Half.png`. Старые `Lapa5_Head_Calibrated_*` относятся к предыдущей механике вокруг края. Это диагностические файлы, не исходные ассеты.

## Калибровочные утилиты

- `python -m unittest discover -s tools -p "test_*.py"` — автономные тесты парсера ASCII FBX, без Unreal.
- `tools/inspect_fbx_skin.py Saved/Lapa5_Head_Analysis.fbx` — список весов и вершин экспортированного меша, Python 3 без сторонних библиотек.
- `tools/calibrate_lapa5_head.py` запускается **в editor Python Unreal**, не обычным Python. Он читает ASCII FBX из Saved и начальную иерархию CR_Lapa5_Head, пишет `Saved/Lapa5_Head_Calibration.json`; ассеты не изменяет. FBX предварительно экспортируется из копии меша через SkeletalMeshExporterFBX с FbxExportOption.ascii=true.
- `tools/validate_lapa5_spherical.py` запускается **в editor Python Unreal** без FBX и без Play. Проверяет фактические pin defaults и провода сохранённого рига: общий центр сферы, оси, диапазон прототипа, отсутствие изменения масштаба и формулу орбитального смещения. Возвращает `passed: true` для трёх когтей; выполнен успешно после переделки.

Если геометрия/референсная поза изменятся, старые константы рига нельзя считать подходящими: повторить калибровку центра и плоскостей, затем проверки радиуса, угла и формы в закрытой, промежуточной и открытой позах. Современный JSON калибровки помечен `motion: sphere_center`.

## Что остаётся прототипом

Внешнее веко теперь раскрывается деформацией геометрии на GPU, но это ещё не окончательная органическая модель. Наличие восьми костей не заменяет проверку всех промежуточных пересечений кожи и когтей. Опора, повреждения, боевые удары и телескопическое втягивание лапы не реализованы. Этап I всего `Task.md` пока не завершён.

## Геометрическое веко

- `SM_Lapa5_EyelidShell`: 6144 треугольника, наружная и внутренняя сферические поверхности радиусами 27 и 26 см в пространстве навершия, соединённые краем отверстия. Компонент `Eyelid` имеет масштаб 1. Коллизия отсутствует, Nanite выключен.
- `Materials/M_Lapa5_EyelidGeometry`: непрозрачный материал без маски; параметр `Opening` перемещает вершины через World Position Offset. Максимальный угловой радиус отверстия — `MaxApertureRadians=1`. При нуле край сходится к переднему полюсу.
- Исходники: `tools/generate_lapa5_lid.py`, `tools/shaders/lapa5_lid.hlsl`, `tools/build_lapa5_lid_asset.py`. Сборщик отказывается перезаписывать существующие ассеты. Исходная ЛАПА5 и старый masked-материал не изменены; сравнительный прототип использует прежнее веко.
- В PIE визуально проверены Amount 1, 0.5 и 0: отверстие сужается, край виден, при нуле глаз полностью скрыт. Снимки: `Saved/Screenshots/Lapa5_geometric_{open,half,closed}.png`.
- После Stop проверка сферического рига прошла для всех трёх когтей; шесть Python-тестов прошли. Тестовые команды не сохранены в экземпляре, четырёхсекундное демо остаётся включённым.
- Это визуальная GPU-деформация, не Morph Target и не деформация коллизии. Управление краем от трёх независимых точек и полная проверка пересечений ещё не реализованы.

### Независимое управление веком

У головы добавлен `SetEyelidOpening(Amount)`, у лапы — обёртка `SetHeadEyelidOpening`. Внутренний `EyelidOverride=-1` означает следование за `Opening`; неотрицательное значение задаёт отдельную цель. `EyelidPosition` плавно идёт к ней через `FInterpTo_Constant` с `EyelidTransitionSeconds=0.4` (время полного хода, минимум 0.01 с). Именно это положение передаётся материалу. Отрицательная команда возвращает к общему сигналу без скачка.

`SetHeadOpening` продолжает менять общий сигнал, но намеренно не отменяет независимое переопределение века, как и отдельные переопределения когтей. Для возврата используйте `SetHeadEyelidOpening(-1)`. Включение `SetHeadDemo(true,4)` сбрасывает переопределения и века, и когтей; выключение демо их сохраняет.

Проверено в PIE:

- При `Opening=1` все три `ClawPosition=1`, а отдельная команда века дала `EyelidPosition=0`.
- После команды открыть веко первое измерение дало 0.084760, затем 1; когти остались в 1.
- При закрытом когте 0 получены положения `[0,1,1]`, а веко осталось в 1. Снимок: `Saved/Screenshots/Lapa5_independent_lid_claw.png`. Коготь частично заслоняет глаз; это не гарантия свободного обзора или отсутствия пересечений.
- Amount 2 ограничен до 1; Amount −0.1 сбросил Override до −1; команда 0.3 дала промежуточное положение 0.906114 вместо скачка.
- Включение демо сбросило Override до −1. После перехода получено `Opening=EyelidPosition=Claw0Position=Claw1Position=Claw2Position=0.726182`.
- Оба Blueprint скомпилированы и сохранены без предупреждений, сферический валидатор прошёл. Play остановлен; команды проверки не записаны в уровень.
