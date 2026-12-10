# Один отдельно разрешённый статический расчёт общей P₀

## Последующий один разрешённый расчёт full bone targets при0/0/0

Standalone calculation завершился exit0, **не tests/Unreal/application**. Initial bone и parent transforms дословно перенесены из read6CBB0EFD4CE3AEE1F2CE22BC549EDEB3; исходные contacts/axes из candidate JSON. Приняты ЯВНЫЕ допущения: rig→eyelid rotation identity/scale0.25/common origin по отдельному component inventory; parents удержаны в initial pose только для этого расчёта; n₀+Z и landmarks остаются непринятыми candidates. Разные reads не доказывают синхронный zero-pose snapshot.

Один вызов цепочки shared calibration→orbit0/0/0→expected bone affine→parent inverse→TRS/quaternion admission. Для измеренных осей **явно выбран axis_alignment_tolerance1e−6 только в этом standalone вызове**; default1e−12/runtime settings не менялись, оси не исправлялись. Углы0: это НЕ проверка орбит/века/скорости в открытых/промежуточных позах. Pose/transition/shader evaluators не запускались.

|Bone|Target origin eyelid-local cm|TRS в eyelid frame|TRS после parent inverse|
|---|---|---|---|
|Circle_004|(0.05049343792822128,−0.014204050022295567,26.999998988278755)|admitted|refused: shear/nonorthogonal basis exceeds tolerance|
|Circle_003|(0.0009336776437095651,0.005695419027720981,26.99999955195708)|admitted|refused: shear/nonorthogonal basis exceeds tolerance|
|Circle_005|(−0.013433685196321802,−0.013276458706430468,26.99999936808877)|admitted|admitted|

Default TRS tolerance1e−10 не ослаблялся. Для всех3 eyelid targets matrix↔quaternion residual2.220446049250313e−16. Target bone ORIGIN не равен attachment P₀: выбранный landmark имеет собственный bone-local offset. Нельзя записать origins непосредственно как3 contact positions или объявить совпадение фактического mesh.

Расчёт выявил реальный blocker local-target пути в этой модели:2 parent inverses не представлены обычным positive TRS в заданном допуске. Не устранять его скрытым усреднением scales/orthogonalization. Общая eyelid matrix пока admit, поэтому следующий возможный путь — **явный перенос в rig-global и SetTransform GlobalSpace**, но eyelid-local НЕ rig-global: нужен дополнительный coordinate transfer. Это направление разработки, не разрешение setters/rig graph edits и не доказательство поведения UE hierarchy под nonuniform parent scale. При engine global→local reconciliation возможна потеря shear; требуется отдельно изучить engine hierarchy/FTransform реализацию.

Supersedes unexecuted статусы соответствующих math functions только для этого нулевого numerical call. Старые unit suites не запускались, новый расчёт не считается тестами/сертификатом readiness. Actual bone targets/local origins/quaternions не применялись; rig/material/mesh/assets не менялись. Полные результаты/assumptions сохранены в shell tool output; автоматических повторов не было.

Последующий read-only hierarchy/graph inventory: `Lapa5RigParentBinding.md`, execution6CBB0EFD4CE3AEE1F2CE22BC549EDEB3. First-parent observations: Circle_004→Bone_001, Circle_003→Bone_002, Circle_005→Bone_003, далее Bone. Execute links Solve→RotateClaw0→1→2. Это не multi-parent/current-pose/offset-semantics certification. Новые matrix candidates не выполнялись/не применялись.

## Source-only перевод к целевым родителям костей

Добавлен `expected_parent_local_claws` в `tools/lapa5_claw_orbit_candidate.py`. **Не импортирован/не запускался/не тестировался**. При target bone map `(A,b)` и TARGET parent map `(P,p)` в одной eyelid-local системе:

`A_local=inverse(P)*A`, `b_local=inverse(P)*(b-p)`.

Функция требует3 явно указанных parent identities/maps/origins в порядке Claw0..2, проверяет входную frame метку, finite/invertibility и reconstruction residual. Parent names пока только переданные строки, не проверенные UObject/bone hierarchy identities. Актуальная иерархия/родители ещё не читались для этого adapter; никакие выдуманные имена не подставлены. Проверки внутри будущего вызова не запускались и не являются отдельными тестами.

Родительские matrices должны описывать ЦЕЛЕВУЮ позу: при движении предка нельзя подставить старый initial/current parent и считать результат правильным. Идентичный root/parent transform не предполагается. Нельзя просто убрать HeadModule Roll или поделить displacement на scale; полный affine inverse учитывает linear map и origin отдельно.

Результат `ExpectedParentLocalClawTransforms` имеет space=`parent_local_affine_not_control_rig_offset`. Это математический LOCAL TRANSFORM, **не local OFFSET** существующего RotateClaw OffsetTransform node. Никаких вызовов ControlRig/mesh, readbacks или dispatch нет. Матрица может содержать shear; quaternion/scale decomposition, Unreal transform multiplication convention и порядок обновления родителей/детей не решены. Предыдущая формулировка «parent inverse отсутствует» superseded только для этой pure math функции, не для полного skeletal integration. Tests/Unreal/assets не менялись; actual parent-local значения не вычислялись.

## Source-only вариант применения через трансформ целой кости

В `tools/lapa5_claw_orbit_candidate.py` добавлен неподключённый `expected_claw_bone_transforms`. **Не импортирован/не запущен/не протестирован**; новых tests/Unreal/assets edits нет. Для исходного bone-local→eyelid-local affine map `p=A*x+b` и rigid orbit proposal `p'=R*p+t` выводятся:

`A_target=R*A`, `b_target=R*b+t`.

Это предполагаемый трансформ кости в общей системе века. Локальные вершины mesh остаются прежними; closed displacement уже входит в orbit translation t. НЕЛЬЗЯ дополнительно применять `propose_closed_bone_offsets` к геометрии: иначе correction будет удвоена. Эти два подхода — альтернативные представления, не последовательные шаги деформации.

Матрицы/origins должны соответствовать исходной нулевой позе той же калибровки. Накопительное применение к последнему кадру запрещено. Функция выполняет арифметические shape/finite/invertibility/proper-rotation проверки будущего вызова, но не удостоверяет происхождение входов или фактический skin mesh. Ни одной реальной матрицы в неё пока не передано.

Для действительно rigid one-bone-weighted когтя такой affine map перемещает всю деталь без редактирования mesh. Историческая документация описывает weight1, но actual current skin weights этим исходником не проверяются. Общий bone map не равен parent-local transform: чтобы использовать ControlRig, требуется композиция eyelid→rig frame, current target parent inverse и знание режима SetTransform/OffsetTransform, reset/init/propagation порядка. При shear/nonuniform scale нельзя молча разложить matrix в Unreal FTransform. Не менять inverse bind/reference pose и не переносить sphere-center pivot под видом этого adapter.

Пока возвращается только `ExpectedClawBoneTransforms` с явным space=`eyelid_local_affine_not_parent_local`. Нет setters/rig calls/material dispatch. Контакт всей геометрии, child hierarchy, freshness и отсутствие столкновений не сертифицированы. Эта source-only композиция не отменяет необходимости проверить реальный mesh после отдельно разрешённого применения на изолированной копии.

## Последующее source-only преобразование координат — без запуска

В `tools/lapa5_claw_rim_calibration.py` добавлен `propose_closed_bone_offsets`, возвращающий отдельный `ClosedBoneOffsetProposal`. **Не импортирован/не выполнен/не протестирован**. Ранее выполненный численный вызов shared-P₀ API эту новую функцию не покрывает. Tests/Unreal/assets не затрагивались.

Вход — shared closed calibration и3 явно переданные row-major linear maps bone-local→eyelid-local в ТОЙ ЖЕ zero pose. Порядок bones строго Circle_004/003/005. Для каждого displacement δ из выполненного расчёта:

`offset_bone_geometry = inverse(A_bone_to_eyelid) * δ_eyelid`.

Матрица должна включать bone rotation и scale плюс относительное преобразование mesh→lid. Translation не входит в преобразование вектора. Не достаточно взять только quaternion или умножить на0.25: imported bone scale≈100 также участвует. Map provenance/синхронность данным API не удостоверяются; реальные матрицы сюда пока не передавались и numerical offsets не получены.

Scaled adjugate inversion отказывает singular/poorly conditioned input и проверяет обратное восстановление displacement перед возвратом proposal. Это внутренний арифметический guard будущего вызова, не выполненный тест или доказательство устойчивости для всех входов. Поддержка общей linear map математическая; shear/nonuniform bone transform нельзя автоматически представлять одним Unreal FTransform без отдельного анализа.

**Ключевое ограничение:** результат — локальное смещение ГЕОМЕТРИИ, не translation кости и не готовое значение ControlRig pin. Сдвиг вершины в bone-local и сдвиг самой bone hierarchy — разные операции. Pivot по центру Sphere не меняется. Mesh/bind-pose edits этим не разрешены и не выполнялись. Нужно отдельно выбрать реализацию rigid retarget через bone transforms/offset composition, сохранив skinning/child hierarchy, прежде чем назначать какие-либо значения ригу.

Выполнен один standalone Python вызов `propose_closed_rim_calibration` по `tools/fixtures/lapa5_shared_pole_candidate.json`. Это численный расчёт, **не тестовый запуск**. Exit0; тесты/Unreal/применение/rig solve/ассеты не затронуты. Никакие другие pose/orbit/transition candidates не исполнялись.

Приняты только как входные допущения: historical candidate landmarks в current bone-transform frame, direction local+Z, outer R27. Два read executions источника не один atomic snapshot. Расчёт не делает эти допущения утверждённой калибровкой.

Общая target P₀ в eyelid-local cm:

`(-8.228775752638024e-14, 4.025412358908701e-6, 27.000000000000366)`.

|Bone|Whole-claw delta X cm|Y cm|Z cm|
|---|---:|---:|---:|
|Circle_004|0.050493395331301094|−0.01420825558883947|1.9999980971278966|
|Circle_003|0.0009323705402236726|0.005691162586416674|1.9999999998889066|
|Circle_005|−0.013433941794579777|−0.013280761769527423|1.9999980904796395|

Это перенос каждого целого когтя из конкретной исходной closed pose. Он НЕ должен добавляться каждый кадр к уже перемещённой геометрии и НЕ является значением bone-local pin. Смещения в eyelid-local; исходный HeadMesh scale/иерархия требуют отдельного transform adapter. Численное получение delta не подтверждает контакт всего основания/отсутствие пересечений finite claws/динамику/общую плоскость промежуточных поз.

Source fixture JSON оставлен входным snapshot: его target_evaluatedfalse относится к содержимому/статусу первоначального документа; последующий расчёт зафиксирован здесь отдельно, не замещает входные наблюдения или actual mesh readback. Шесть старых radial tests не перезапускались и не покрывают новый shared-pole API; один успешный вызов не считается unit verification.
