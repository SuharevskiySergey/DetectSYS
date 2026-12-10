# Контролы1, закрытый силуэт: source-only путь к mesh

## Разрешённая проверка через Preferences: поза дошла до mesh

Пользователь отдельно разрешил запись/восстановление user preferences, глобальные realtime effects, одну сборку/2 rig update/mesh readback/условный снимок. Исходные native reads throttle=True/realtime=false/PIEfalse. Четыре компонента зарегистрированы, далее два explicit rig update, preview mesh tick armed. Configure Editor Preferences category EditorPerformanceSettings/bThrottleCPUWhenNotForeground=false success; realtime=true readback **true**.

Read665D3B66478E9FCC8BB806A5EF780EAE: все3 mesh transforms изменились и совпали с открытыми rig world transforms с точностью до rounding. Тем самым для ЭТОГО preview подтверждён перенос computed pose в skeletal mesh после эффективного editor animation ticking. Число mesh ticks не измерено; это не one-tick latency/performance/GPU pixel/collision/animation acceptance.

Mesh tick/editor animation выключены; realtime=false и preferences throttle=True восстановлены до кадра. После cleanup native reads дополнительно подтвердили throttle=True/realtime=false/PIEfalse/исходную камеру. User settings ini был записан через Preferences, не обещать его byte-identical snapshot.

Кадр `Saved/Screenshots/Lapa5Isolated_b1d17be8_mesh_open.png`,1484×862/shadersCompiling0, просмотрен: три когтя раскрыты вокруг глаза, радужка и зрачок видны, круговая оболочка открыта. Когти остаются примитивной треугольной геометрией с тёмными поверхностями; не финальная художественная модель. Capture not-realtime warning ожидаем: для кадра realtime уже восстановленfalse. Один ракурс/полностью открытая поза не удостоверяет отсутствие промежуточных пересечений/свободный обзор всех направлений.

Exact owned actor удалён/session removed/camera restored/9 protected saved hashes unchanged/no asset or level save/compile/PIE. **source_values_unchanged=false:** у существующей головы Elapsed2566.071044921875→3777.24658203125; остальные7 записанных полей совпали (Opening/EyelidPosition/Claw0..2Position0,Override−1,DemoStartTime0). Это разрешённый наблюдаемый global editor-tick эффект, не стерильный isolated run. Elapsed не откатывался; полное in-memory состояние остальных объектов не сертифицируется.

Journal `Saved/Lapa5ThreePointPreview_b1d17be85c7b44a0b92ac97c37283bd4.json`, outcome mesh_bones_applied_after_effective_realtime,updates2. Cleanup7CE16E93416145E0AD690194A5269262. Новый runtime fix существующей головы не установлен; дальнейшие проверки/asset changes требуют отдельного scope.

## Разрешённое native reflection чтение Performance settings — успешно

После остановки PIE отдельно разрешено только чтение settings class. inspect.inspect_class(kind=class,classPath=/Script/UnrealEd.EditorPerformanceSettings) success: native UnrealEd class, config=true, editable Bool bThrottleCPUWhenNotForeground, current CDO defaultProperties="True". Exact defaultObjectPath `/Script/UnrealEd.Default__EditorPerformanceSettings`. Отсутствие готового unreal.EditorPerformanceSettings Python type не означает отсутствие отражённой настройки.

Это подтверждает путь чтения/исходное значение; setter/восстановление через Python generic UObject ещё не проверены и не выполнялись. Возможный уже описанный штатный путь mutation — configure_editor preferences category EditorPerformanceSettings с точным полем, но он сохраняет settings ini, требует отдельного нового scope с restoration/readback. Не выполнять window unthrottle без плана восстановления. В этом шаге нет настроечных изменений/preview/solve/tests/PIE/save.

## Отдельно разрешённая остановка Simulate/PIE

После readback isSimulating=true/isPIEActive=true пользователь отдельно разрешил остановить текущую сессию и прочитать состояние, без новых проверок. control_editor.play(control=stop) success; последующее editor_settings: world /Game/ThirdPerson/Lvl_ThirdPerson,isSimulating=false,isPIEActive=false. Никакого нового PIE/preview/solve/throttle change/compile/save. Остановка не является диагностикой передачи позы и не возобновляет ранее исчерпанные scopes автоматически.

## Разрешённая unthrottle-попытка остановлена до любых изменений

Пользователь явно разрешил временную отмену background throttle/восстановление настроек/одну диагностическую попытку с глобальными editor effects и остановкой при сбое. Исходный viewport read показал realtimefalse/PIEfalse. Первый Python preflight D434314B43800A0FA6AEAA93058067DA получил AttributeError: unreal.EditorPerformanceSettings не экспортирован. Ошибка ДО чтения/записи настройки, begin/spawn/rig/mesh-tick. Поэтому настройка/realtime не менялись, preview не создавался, диагностических update/кадра нет. Новую реализацию доступа к settings в этой попытке не пробовали.

Создан только session Python module; удалён cleanup8A04A0B446F6D8C3276530B7BEEF83C4, _shell=None подтверждено. Ответ cleanup назвал world `/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson`, в отличие от начального editor world. Это наблюдаемое изменение контекста во время задачи; PIE этой задачей не запускался и не останавливался, причина перехода не установлена. Новые editor действия требуют перепроверки состояния/нового scope, не останавливать чужую PIE автоматически.

## Повтор после сообщения пользователя «Unreal открыт» — остановлен ДО сборки

Отдельно разрешён один повтор в прежнем realtime scope без unthrottle, с остановкой при повторной блокировке. Вначале прочитан viewport: isRealtime=false/PIEfalse. Попытка realtime=true снова вернула actual realtime=false/heldBy Background Process. Исходное realtime=false восстановлено штатной configure_viewport, подтверждено ответом. Поэтому preview не создавался, rig update/mesh tick/снимки не выполнялись. Не делать дополнительных попыток по одному «продолжай» и не утверждать, что пользователь не вывел окно: фиксируется только состояние, сообщённое мостом во время запроса. Настройка фонового throttling не менялась, save/compile/PIE не было.

## Разрешённая realtime-попытка: фактический realtime удержан background throttle

Отдельно разрешены глобальные editor-tick эффекты краткого realtime-окна. Исходный inspect viewport isRealtime=false. Одна сборка/4 native registrations/2 rig updates/замеры; preview mesh tick включён. configure_viewport realtime=true сообщил success запроса, НО readback realtime=false/heldBy="Background Process": редактор в фоне с Use Less CPU when in Background. Это **не выполненная realtime-проверка обновления mesh**. Unthrottle/переключение настроек не выполнялись и автоматически не разрешены.

Следующий read показал3 mesh transforms unchanged. Mesh tick/editor animation выключены, configure realtime=false подтвердил исходное значение. Снимок не делался (условие изменения pose не выполнено). Owned preview удалён/camera restored/session removed/9 saved hashes unchanged/8 source fields unchanged. Journal `Saved/Lapa5ThreePointPreview_51fcdf49487f444fa0b3370af28960c7.json`, outcome realtime_held_background_no_pose_change,explicit_update_calls2,realtime_restoredtrue/realtime_afterfalse. Cleanup1425278347ECEF6E943A49B4ECB7937C. No save/compile/PIE/новых попыток; неизменность всех global in-memory объектов не сертифицируется, хотя8 source полей совпали.

Следующее практическое решение: пользователь может вывести Unreal в foreground, не меняя настройки throttling; затем отдельно согласовать новую bounded проверку. Повтор автоматически не запускать, предыдущую не считать доказательством неработающего mapping или успешного realtime ticking.

## Source-only объяснение нулевого эффекта tick-window

UE5.6 SkeletalMeshComponent.cpp5164–5171: SetUpdateAnimationInEditor только устанавливает bUpdateAnimationInEditor у registered component, не вызывает непосредственный refresh/tick. ShouldTickPose1816–1823 и ShouldUpdateTransform1771–1792 разрешают обновление в editor при флаге, но не создают сами world/component tick.

EditorEngine.cpp1931: IsRealtime выбирает LEVELTICK_ViewportsOnly, иначе LEVELTICK_TimeOnly. LevelTick.cpp1411–1417: bDoingActorTicks требует TickType!=LEVELTICK_TimeOnly. Поэтому выставленные флаги компонента без realtime могут не дать ни одного обычного tick. Это source-механизм, согласующийся с прошлым отрицательным окном; actual runtime TickType/счётчик в том run не измерялись.

Не трактовать get-method docstring «force tick» как синхронное выполнение. Не включать realtime автоматически: он изменяет editor-world ticking, а не только выбранный mesh; могут выполняться другие editor tick/callback объекты существующего уровня. Предыдущий mesh-only scope такого глобального расширения не разрешал. Следующий путь требует отдельного решения: поддерживаемое адресное синхронное обновление mesh либо отдельно согласованное краткое realtime-окно с честным раскрытием глобальных эффектов. Поддерживаемый Python tick_animation/refresh всё ещё отсутствует; reflection/private call_method обход не предлагается.

В этом разборе только прочитаны исходники engine, без editor calls/нового ticking/preview/tests/asset edits.

## Разрешённое окно mesh-only editor animation tick: изменений не наблюдалось

Одна новая сборка/4 native component registrations, ровно2 rig update с замерами; controls1/rig bones moved/mesh bones stale воспроизведены. Затем ТОЛЬКО preview skeletal mesh set_update_animation_in_editor(true),set_component_tick_enabled(true), до следующего read. Rig tick/update_in_editor остались false, дополнительных rig update не было. После read в finally mesh tick и editor animation update выключены.

Readback85664E0D4C9BC22A9B1374857335902D: все3 mesh world transforms **не изменились**, rig transforms остались открытыми; AnimInstance ControlRigAnimInstance. Число реально выполненных mesh ticks **не измерялось**, возможно0; viewport realtime не включался. Не делать вывод «tick точно выполнялся и не помог» или «mapping доказанно сломан». Это отрицательный результат наблюдения при выставленных флагах, не трассировка исполнения animation evaluation.

Снимок условно разрешался только при изменении pose — поэтому НЕ сделан. Повторов/нового solve нет. Owned actor удалён/camera restored/session removed/9 protected hashes unchanged/8 source head fields unchanged. Journal `Saved/Lapa5ThreePointPreview_3c478148b57f4c0eb5b509cda4b8ced5.json`,outcome mesh_tick_window_no_observed_bone_change,explicit_update_calls2,mesh_tick_disabledtrue. CleanupE9DBE7E0419BF3AEAD0E11AAB6E280ED. No save/compile/PIE/live-head changes. Дальше source review условий editor tick/animation evaluation и mapping, не автоматическое расширение realtime/PIE.

## Отдельно разрешённый замер3 костей — расхождение подтверждено

Одна isolated assembly,4 native registration/owner проверки, preparatory zero update и target update — ровно2. В world space прочитаны3 существующих bone names Circle_004/Circle_003/Circle_005 (rig names/mesh indices проверены). После preparatory до target rig и mesh positions приблизительно(0,0,4075); после target:

|Кость|Rig world после target, cm|Mesh после target|
|---|---|---|
|Circle_004|(-64.8741,-37.6345,4000)|остался в прежнем transform|
|Circle_003|(0.0294,75.0000,4000)|остался в прежнем transform|
|Circle_005|(64.9817,-37.4483,4000)|остался в прежнем transform|

Rig quaternions также изменились; все mesh translations/quaternions/scales по readback ДО/ПОСЛЕ остались одинаковыми. Anim instance class `/Script/ControlRig.ControlRigAnimInstance`; controls target1/1/1 удержались. Это подтверждает computed-rig vs skeletal-mesh pose mismatch в этом preview без post-solve animation refresh. Не доказывает, что именно дополнительный tick исправит его: содержимое proxy StoredTransforms/полнота resolved mapping отдельно не прочитаны.

Один measurement run `3343478346FBBF117901909B4C5C8BA1`. Journal с полными transforms/values `Saved/Lapa5ThreePointPreview_c84ec222c5fe4e78babd7452dd23fe46.json`. Cleanup в finally выполнен: exact actor удалён/camera restored/session removed/9 protected saved hashes unchanged/8 source BP fields unchanged. Нет animation tick/refresh/новых снимков/save/compile/PIE/изменений live головы. Дополнительные execution требуют нового разрешения. `_bone_snapshot` и optional measure_bones path исполнены в этом scope, не standalone suite/все диагностические входы.

## Отдельно разрешённый read-only Python API preflight

Execution7877E682410E1ABC83B89CABB2540A1E прочитал только class docstrings/наличие bindings. Подтверждены ControlRigComponent.get_bone_transform(bone_name,space),get_element_names/get_control_rig; skeletal get_bone_index/get_bone_transform/get_anim_instance. Bone transform getter возвращает component transform при отсутствии кости: перед чтением ОБЯЗАТЕЛЬНО проверять index != INDEX_NONE и наличие rig element, иначе ложное совпадение поз возможно.

Skeletal tick_animation/refresh_bone_transforms и ControlRig.is_additive в Python отсутствуют. set_update_animation_in_editor доступен, но его docstring говорит force tick component/update animation/refresh — это включение editor animation ticking, НЕ однократный read-only refresh. Не включать автоматически и не выдавать за один гарантированный animation step. Direct mapped-element doc содержит публичные metadata поля, но не доказывает доступ к resolved SceneComponent/indices или полноту runtime mapping.

Никакие getters на объектах, создание/импорт сборщиков, refresh/tick/rig/solve, tests/снимки/save не выполнялись. Следующий возможный bounded diagnostic — отдельно разрешённая сборка+два rig update с замерами костей в общей world space и anim class; без animation tick/refresh на первом этапе. Дальнейшее решение зависит от результатов; не обещать заранее, что force editor tick исправит позу.

После двух разрешённых update controls1/1/1 удержались, но кадр не подтвердил открытую геометрию. Ни нового запуска, ни refresh, ни rig/asset edits в этом разборе нет.

## Найденная граница

UE5.6 ControlRigComponent.cpp:

- Update486–550 вычисляет rig, но сам факт выполнения не удостоверяет нужные bone transforms.
- HandleControlRigExecutedEvent1916–1918 вызывает TransferOutputs.
- Non-additive ветка TransferOutputs1650–1704 берёт hierarchy global transforms, конвертирует rig/mapping space и записывает их в `FControlRigAnimInstanceProxy::StoredTransforms`. Это данные для дальнейшего anim evaluation, не сам mesh/render readback. Additive-ветка устроена иначе; actual rig additive mode в run не записан.
- Initialize466–470 отдельно отмечает необходимость skeletal animation update in editor, иначе proxy Evaluate при editor-движении не вызывается; настройка зависит от bUpdateInEditor.
- HandleControlRigPreConstructionEvent1847–1855 явно делает TickAnimation/RefreshBoneTransforms/FinalizeBoneTransform/render dirty для mapped mesh, но это **до construction**, не доказанное обновление после целевого второго solve. PostForwardsSolve1901–1913 только вызывает соответствующий event.

В нашем helper skeletal component tick выключен, rig.update_in_editor=false. Поэтому отсутствие пост-solve mesh refresh — обоснованный кандидат старой отображаемой позы. Но нельзя объявлять его единственной причиной без замеров: пустой/неправильный mapping, rig bones без изменения, неправильный space/scale, отсутствие нужного anim proxy тоже ещё не исключены.

## Что измерить в будущем ограниченном scope

1. Записать actual rig class/additive mode, mapped elements для Circle_004/Circle_003/Circle_005 и anim instance class preview mesh. Controls1 недостаточно.
2. Сравнить rig bone transforms до/после целевого solve с skeletal mesh bone transforms в одной согласованной системе координат. Не сравнивать rig-space и world-space напрямую; компоненты имеют scale0.25 внутри actor scale3.
3. Только если rig bones изменились, а mesh нет, отдельно применить один поддерживаемый mesh-only animation/pose refresh. Сначала проверить API contract: такой вызов может выполнять animation logic, а не только «перерисовку». Его нельзя выдавать за read-only или бесплатный render tick. Не включать постоянный tick/editor realtime и не добавлять rig update автоматически.
4. Повторно прочитать mesh bones, затем кадр только в разрешённом scope. Если mapping неверен — не маскировать refresh-ом.

Один mesh refresh здесь **не выполнен**; доступность Python TickAnimation/RefreshBoneTransforms не подтверждена. Прямые внутренние методы через call_method не предлагаются как обход отсутствующего binding. Возможный следующий read-only preflight — доступные getter/refresh signatures, без создание новой сборки и без вычислений. Live голова/лапа остаются нетронутыми; новый execution needs permission.
