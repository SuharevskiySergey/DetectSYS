# Круговое веко: source-only инвентаризация

**Позднейшее уточнение экземпляра:** `Lapa5CurrentHeadObservation.md` — существующий child head у BeholderLeg_Demo сейчас использует MID старого masked M_EyeLid_Prototype, хотя BP template выше показывает геометрический материал. Причина не установлена, ничего не исправлялось. Template verification не распространять на текущий instance/runtime material.

## Последующая отдельно разрешённая read-only инспекция Unreal

Пользователь отдельно разрешил чтение assignment/Blueprint-связи, без изменений, игровых вызовов, compile/save/preview/tests/PIE. Выполнены3 read capabilities: `inspect.get_blueprint_details` для `/Game/BeholderPrototype/BP_Lapa5_Head`, `blueprint.read_graph_as_code` только EventGraph и `inspect.inspect_object` material для M_Lapa5_EyelidGeometry. Все success, без warnings в ответах. Никакие mutation/game function вызовы не выполнялись.

Подтверждено в текущем Blueprint asset:

- SCS `Eyelid`, parent EyeRoot, scale(1,1,1), mesh `SM_Lapa5_EyelidShell`, material `M_Lapa5_EyelidGeometry`. Трёхточечный prototype/dense256 здесь не назначены.
- Reported compileStatus BS_UpToDate/hasCompileErrors=false — прочитанный статус, не новая компиляция.
- EventGraph37 nodes/48 links: OnPreForwardsSolve(HeadRig) → SetOpening → SetEyelidPosition → SetScalarParameterValueOnMaterials, target Eyelid, literal parameter name `Opening`.
- `8CDC0A64404AB157C6738A839555425F.Output_Get` напрямую связан с `3C6C588944E646141FB319A2E014FB56.ParameterValue`; exec этих узлов также соединён. Вход позиции приходит из FInterpToConstant, current EyelidPosition, target SelectFloat(clamp(EyelidOverride,0,1),Opening,EyelidOverride>=0), speed1/max(EyelidTransitionSeconds,0.01).
- Defaults EyelidOverride−1/EyelidPosition0/EyelidTransitionSeconds0.4; material scalar parameters Opening0/MaxApertureRadians1 прочитаны и resolved=true.

Вывод: текущий asset assignment и граф передачи скаляра соответствуют выбранному круговому пути. Нет обнаруженной необходимости переназначать материал или менять граф. Это inspection определения Blueprint/материала, НЕ всех placed-instance overrides, runtime MID, исполнения callback, фактических GPU позиций/визуальной приёмки или collision. Полный live shader custom code не перечитывался этим scope. Supersedes «live assignment/BP не инспектировался» ниже только в указанных пределах. Никакие утверждения о новых сравнительных file hashes не делаются: hash snapshot в этом чтении не снимался.

После выбора варианта1 прочитаны существующие исходники/документация. Никаких editor calls, импортов Python-модулей, тестов, игровых вызовов или изменений ассетов не выполнялось.

## Уже существующий путь

`tools/shaders/lapa5_lid.hlsl:11` задаёт `aperture=saturate(Opening)*clamp(MaxAperture,0.01,1.4)`. Апертура не зависит от phi: граница на каждой сфере лежит в плоскости постоянного Z и является кругом до полигональной аппроксимации. Для rim t принудительно0. При Opening0 круг схлопывается, что само по себе не гарантирует корректной закрытой топологии.

`tools/build_lapa5_lid_asset.py:78–98` описывает scalar material parameters `Opening` (default0), `MaxApertureRadians` (default1); последний подключается к custom input `MaxAperture`. Имена material parameter и custom input различаются намеренно. Это существующий builder, не команда на повторную установку. По `docs/Lapa5Head.md` используется `/Game/BeholderPrototype/Materials/M_Lapa5_EyelidGeometry` и `/Game/BeholderPrototype/SM_Lapa5_EyelidShell`, радиусы27/26см, без collision.

## Управление по существующей документации головы

- `BP_Lapa5_Head.SetEyelidOpening(Amount)` / обёртка лапы `SetHeadEyelidOpening(Amount)`: независимая цель0..1; отрицательная команда возвращает следование общему раскрытию.
- `EyelidOverride=-1` означает следование `Opening`; `EyelidPosition` плавно идёт к цели и передаётся материалу как `Opening`.
- Документирован `FInterpTo_Constant` с полным ходом `EyelidTransitionSeconds=0.4`, минимум0.01с.
- Общее `SetHeadOpening` не сбрасывает отдельное переопределение века. Включение демо сбрасывает override века/когтей, поэтому демо нельзя незаметно использовать как независимый тест века.
- Жёсткие орбиты когтей вокруг Sphere не меняются выбором круговой границы. Следование общему сигналу по умолчанию не означает привязку формы к мировым положениям когтей.

Эти Blueprint-сведения взяты из `docs/Lapa5Head.md:27–34,101–122`, а не из текущего live graph. Документация содержит исторические измерения; они не переисполнялись и не являются новой приёмкой. В найденных standalone-исходниках нет полного определения актуального BP-графа передачи EyelidPosition, поэтому live-соответствие пока не удостоверено.

## Вывод

Выбранная пользователем форма уже представлена существующим scalar shader и документированным интерфейсом. Нет source-only основания менять mesh, назначать трёхточечный материал с равными anchors или добавлять новый контроллер. Сохраняем существующий круговой путь; трёхточечный материал и256 shell — отдельные эксперименты.

Если потребуется следующий editor-этап, отдельно согласовать только read-only inspection текущего material assignment, scalar parameters и BP-связи EyelidPosition→Opening. Не выполнять игровые функции/компиляцию/превью/PIE и не переназначать материалы под видом чтения. После inspection любые выявленные изменения согласовывать отдельно. До этого статус: source/documentation match, live-state unverified; не «переустановлено» и не «вся голова проверена».
