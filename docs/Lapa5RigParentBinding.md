# Текущие родители когтей и порядок операций: read-only inventory

## Source-only разбор сброса после shared-P₀ диагностики: delayed initialize

Новых editor calls/tests/diagnostics/numerical runs не было. Прочитан UE5.6 ControlRigComponent.cpp:137–167,208–218,358–398,486–510,1275–1353. Найден конкретный conditional reset path:

1. `OnRegister` очищает ControlRig pointer и выставляет native `bNeedToInitialize=true`. Также меняет PrimaryActorTick owner flags (bStartWithTickEnabled/bCanEverTick/bTickEvenWhenPaused true).
2. `TickComponent` первым делом, при pending flag, вызывает `Initialize()` и снимает bNeedToInitialize. Только ПОСЛЕ этого проверяет bUpdateRigOnTick и может return.
3. `Initialize` сбрасывает hierarchy pose All к initial и вызывает RequestInit. Native Update при reset_transform_before_tickFalse пропускает только свой Bone reset, не отменяет Initialize/OnRegister reset.
4. Явные Initialize/class setter и два manual update сами по себе не доказывают, что pending bNeedToInitialize из OnRegister был снят: снятие видно в TickComponent. Флаг native bool без UPROPERTY, не планировать guessed get_editor_property или offset read.

Это объясняет, почему `update_rig_on_tick=False` НЕ является достаточным запретом lifecycle initialization, если TickComponent всё-таки вызван. Прежняя diagnostic assembly отключала component tick и actor tick, но actual tickcount/позднее сохранение tick flags не измерялись. Component creation/re-registration могли менять lifecycle; фактическая ветка в данной попытке НЕ атрибутирована. Нельзя объявлять найденный source path установленной единственной причиной или заявлять, что disabled tick непременно исполнился. Нет основания менять engine native flag или пропускать reset скрытым доступом.

### Уточнение будущей диагностики (ещё не разрешена/не выполнена)

Если будет отдельно согласована следующая bounded попытка, сначала завершить registration/initialization/mapping lifecycle, дать один измеряемый owned-component tick window **ДО target assignment**, затем подтвердить сохранение component/rig instance identity, mapping и tick settings. Только затем назначать P₀ target. Первый lifecycle window нельзя считать выполненным по одному ручному update; потребуются supported observations, без приватного bNeedToInitialize hack. Политика runtime old-offset/графа и actual mesh readback всё ещё отдельные условия.

Нет повторного solve/нового realtime/throttle окна или изменений script behavior текущим source review. Предыдущий диагностический результат остаётся неудачным, не переинтерпретируется как успешная передача позы. Материалы/риг/ассеты/настройки редактора не менялись.

## 2026-11-29: разрешённая диагностика с unthrottle выполнена — target НЕ удержан

Пользователь отдельно разрешил одну temporary closed-pose диагностику с временными global CPU throttle/realtime изменениями и возможным обновлением других объектов/таймеров. Initial native state PIEfalse/simfalse/realtimefalse/throttleTrue. Создан один transient Actor с2 owned native registered/non-template/exact-owner components: SkeletalMesh и ControlRig.6 lifecycle delegates проверены unbound; actor/rig ticks и rig update-in-editor/update-on-tick выключены. На owned rig reset_transform_before_tickFalse. Только preview mesh впоследствии получил editor animation/component tick window.

Новый `tools/diagnose_lapa5_shared_pole_once.py` выполнен ОДИН раз: assembly `018A3021450BB72D61E6C8897C1835A5`, target stage `33FEB07740C92A83E95E72B8BA9EEF15`, measure `BE8B4FFA4A10C3D54659EC934D1944A0`, cleanup `61A3A2CE4306EC8143DB04B074D172AC`. Это отдельно согласованный диагностический сценарий, не unit/full suite. Прочие candidate modules не запускались.

Ровно2 явных rig.update(0): preparatory warmup, затем target publication. Controls0..2 явно0. Из asset initial transforms +исторической fixture получены closed contacts в preview eyelid-local; P₀≈`(0,4.025412181363208e−6,27.00000089406967)`. Для каждого когтя target translation задан через component.set_bone_transform в RIG_SPACE, closed delta переведён из eyelid в rig множителем4. Rotation/scale сохранены. Сразу после второго update getter рига подтвердил target origins≈z108 model units (R27 после .25 scale).

Initial WorldGridMaterial warning для нового mesh устранён ДО следующего шага: slot0 только temporary mesh назначен существующий M_EyeLid_Prototype, не новый asset/не live head assignment. Это не shell material/GPU визуальная проверка, скриншоты не делались.

Preferences bThrottleCPUWhenNotForegroundTrue→False, затем native realtimeTrue confirmed. Один mesh animation window, без дополнительных explicit rig updates. Измеренные контакты по mesh bone transforms +4 old fixture vertices:

|Bone|Distance contact→P₀ (eyelid-local cm)|Max vertex→target error cm|Max pairwise length change cm|
|---|---:|---:|---:|
|Circle_004|2.00068673313546|2.0006871645234092|2.0605739337042905e−13|
|Circle_003|2.0000092087140837|2.000009454275335|1.1368683772161603e−13|
|Circle_005|2.000088197134182|2.0000887747611227|1.4210854715202004e−13|

Mesh остался около R25. ВАЖНО: дополнительное read-only чтение ПОСЛЕ окна показало, что **сам rig также вернулся к initial origins≈z100**, хотя сразу после publication былz108. Anim instance — ControlRigAnimInstance. Поэтому нельзя приписать результат исключительно proxy transfer/shear/stale mesh. Не установлено, когда/почему rig target был утрачен: повторная evaluation/reset/lifecycle/animation path не атрибутированы. Малое pairwise изменение лишь показывает сохранение формы в наблюдённой старой позе, не успешный rigid retarget или точный контакт. Число фактических editor animation ticks не измерялось.

Без повторов: mesh update/tick выключены; realtimeFalse/throttleTrue восстановлены и **независимо native прочитаны**; actor удалён exact reference, camera restored+readback match, session module удалён.9 protected saved asset/map SHA256 unchanged. Receipt `Saved/Lapa5SharedPoleDiagnostic_2c5c0c386668495586f767d3008d8c1e.json`.

**Разрешённый global эффект:** source head Elapsed изменился0→99400.875; остальные7 записанных source pose/demo fields совпали. Elapsed не откатывался вслепую. User settings INI был записан/восстановлен семантически, byte-identical не заявляется. Нет PIE/compile/asset-level save/source head setters/rig graph edits/постоянной коррекции. Дальнейшая атрибуция reset и любые новые diagnostics требуют отдельного scope; automatic retry не выполнялся. Этот result supersedes «closed diagnostic не запускался» только для данной одной попытки, НЕ означает готовность P₀ к installation.

## 2026-11-29: отдельно разрешённая foreground retry также заблокирована

Пользователь через scope question подтвердил foreground и разрешил ОДНУ новую closed-pose diagnostic/realtime попытку без CPU throttle changes. Native initial state PIEfalse/simfalse/shaders0/realtimefalse. Запрос realtimeTrue снова вернул actualfalse/heldBy Background Process. Это наблюдение bridge, не опровержение сообщения пользователя о foreground. RealtimeFalse восстановлен/native confirmed.

Согласно stop condition остановка ДО создания копии: ни spawn/rig init/solve/update/mesh ticks, ни camera/material/assets/CPU preferences изменения не выполнялись. Диагностика actual контакта/формы не выполнена, новых numerical результатов нет. Повторной realtime попытки не было. Нельзя многократно повторять совет «foreground» как установленное решение: этот отдельно разрешённый foreground retry его не обеспечил. Следующая развилка — явно согласованное временное изменение background throttle с восстановлением либо иная поддерживаемая схема synchronous refresh; ни то ни другое автоматически не разрешено.

## Отдельно разрешённая realtime попытка: background throttle, остановка до сборки

Initial native reads: PIEfalse/simfalse, viewport realtimefalse, camera(−1099,1600,1250). Одна разрешённая попытка configure_viewport realtimeTrue вернула actualfalse/heldBy=`Background Process` (`Use Less CPU when in Background`). Restore realtimeFalse выполнен и native reply подтвердил false. Причина только по ответу editor bridge, не утверждение о действиях пользователя.

Настройка CPU throttle/unthrottle не менялась. Не было spawn/инициализации/solve/update/mesh ticking/camera changes/tests/asset save/compile/PIE и повторных попыток. Temporary object/session не создавались, cleanup не требуется. Realtime intent восстановлен, не оставлен pending enable. Поэтому target→mesh residual диагностика НЕ выполнялась, численные ошибки контакта/формы не получены.

Содержательный следующий вариант: отдельно согласованная попытка после foregrounding редактора, либо явно разрешённое временное снятие background throttle с сохранением/восстановлением настройки (глобальные editor effects надо принять отдельно). Не использовать текущую блокировку как разрешение на preferences writes/автоматический retry.

## Разрешённая one-closed-pose диагностика остановлена ДО временной сборки

По согласию на один diagnostic scenario (не blanket tests) выполнен только preflight. Native viewport read: isRealtimefalse, editor world/PIEfalse, shaders0. Python docstring read `7C815A81411E3852414A3AA7AE19721B`: SkeletalMeshComponent.tick_animation/refresh_bone_transforms/finalize_bone_transform отсутствуют; set_update_animation_in_editor есть, но явно force tick, не synchronous one-shot refresh. ControlRigComponent.set_bone_transform/update есть; ни один из этих methods не вызван.

Ранее source review показывал возможный synchronous mesh refresh в ControlRigComponent construction lifecycle (`ControlRigComponent.cpp:1847–1855`), но это не общий post-target refresh API: повтор construction может сбросить pose/исполнить lifecycle. Не использовать её скрыто как замену отдельному animation update. Setter alone/rig-global readback не подтверждают target mesh.

С учётом non-realtime viewport и прежнего установленного stale-mesh поведения **сценарий остановлен до spawn/setter/solve/update**. Не создавались owned actors/modules, камера не менялась — очищать нечего. Ни tests/pose/material/rig graph/asset writes/compile/PIE/settings changes не было. Diagnostic scope включает остановку при необходимости realtime; он НЕ разрешал realtime или временное unthrottle.

Для содержательного actual mesh measurement нужен отдельно согласованный ограниченный realtime/animation window на isolated components. Глобальный realtime может затронуть callbacks других существующих объектов; background-throttle preferences нельзя менять молча. Нужны сохранение/восстановление и readback исходного состояния; прошлый успешный realtime diagnostic также изменил source head Elapsed, так что «только копия без любых global effects» обещать нельзя. Альтернативно требуется supported synchronous native refresh capability с отдельно проверенным контрактом; его отсутствие в Python не разрешает call_method/private обход.

## Source-only установлен полный proxy→local conversion участок

Прочитаны UE5.6 `ControlRig/Private/ControlRigAnimInstance.cpp:16–52` и `Engine/Source/Runtime/Engine/Public/BonePose.h:904–942`. Без tests/Unreal/numeric executions/build/engine-plugin-assets changes.

Non-additive StoredTransforms не минует local pose: proxy Evaluate записывает значения через SetComponentSpaceTransform, затем вызывает `FCSPose<FCompactPose>::ConvertComponentPosesToLocalPosesSafe`, сбрасывает Output в ref pose и переносит рассчитанные local transforms только для ModifiedBones. Safe conversion идёт от детей к родителям, при необходимости вычисляет parent component pose, затем вызывает `SetToRelativeTransform(parent)` и NormalizeRotation. Следовательно, immediate clean rig-global cache НЕ гарантирует exact target component affine на render после этой стадии.

Это source-level основание отказаться от тезиса «достаточно GlobalSpace, local shear не имеет значения». Но оно **НЕ доказывает заметного искажения текущего когтя**: прошлый source numeric gate1e−10 строгий, исходная parent scale отличается от uniform лишь малыми roundoff величинами. Размер actual UE local→component residual/смещение mesh landmark не измерен. Нельзя объявлять их художественно значимыми или начинать scale-remodel/ref-skeleton repair без измерения. Exact affine несовместимость и визуально недопустимая ошибка — разные критерии.

Текущий conditional вывод: full target путь может быть пригоден как контролируемая численная аппроксимация, если отдельно согласованы позиционный/угловой/shape error budgets и измерен actual mesh результат. Либо потребуется другая skeletal representation, если budgets не выдержаны. Ни молчаливого увеличения допуска, ни normalization родительских scales, ни изменения bind/reference/mesh на этом шаге нет.

Перед предложением нового controlled execution scope требуется задать критерий: distance между рассчитанным contact target и фактическим mesh landmark в eyelid-local, расстояния между всеми вершинами rigid claw до/после, radius остаток, quaternion/scale reconstruction и соответствие material plane. Одного rig-global readback недостаточно. Current source head144 mapping metadata и отсутствие runtime instance не исправлены; свежий isolated instance non-additiveFalse observation относится только к нему. Новых mesh previews/solve/ticks/realtime/PIE не разрешалось/не выполнялось.

## Отдельно разрешённая isolated initialization: instance bIsAdditive=False

Один transient native Actor +ОДИН ControlRigComponent создан через SubobjectDataSubsystem (null BlueprintContext, возможные reconstruction/editor broadcasts). Execution `46627D924AF0392838677C901AB7AD1A`; tick actor/component/update_in_editor/update_rig_on_tick отключены.6 lifecycle delegates unbound до/после назначения существующего `CR_Lapa5_Head_C`. Class setter инициализирует rig; дополнительных явных Initialize/solve/update не вызывалось, mesh/mapping не добавлялись. Начальный native state PIEfalse/simfalse/shaders0.

Native exact component inspection подтвердил isRegisteredtrue/isTemplatefalse/exact owner и сохранённый указатель на `...Actor_UAID_10FFE0113390DC1703_1339301874.ControlRig.CR_Lapa5_Head_C_0`. Отдельный native read именно этого EXISTING instance property `bIsAdditive` вернул **False**, missingProperties[]. Это подтверждает non-additive режим freshly initialized isolated instance текущего класса, **НЕ current source head** (его stored pointer был None), не гарантия будущей смены режима.

Контекст source TransferOutputs: для такого non-additive режима ожидается global→mapping→anim-proxy path; данный probe не имел mesh/mapping и не исполнял TransferOutputs посредством update. Поэтому shear/global pose survival/render contact/mapping readiness не проверены. Инициализация могла выполнять внутренние lifecycle work; «explicit updates0» не равно «нулевое внутреннее выполнение».

Exact owned actor уничтожен, камера восстановлена/readback matches, session module удалена; cleanup execution `C44C3B7A41038112D4A0D3B883FBC8AA`. Не было тестов, движения/mesh poses, realtime/PIE/compile/asset-level saves/существующей головы edits. Protected hashes в этом scope не измерялись: неизменность всех файлов не заявляется. Новая сборка/solve/preview требуют отдельного разрешения.

## Native instance-pointer read: ControlRig=None, остановка без setup

По отдельно согласованному read-only продолжению native editor-state read: PIEfalse/simfalse/shaders0. `inspect.inspect_object` exact existing HeadRig component с propertyNames=[ControlRig] вернул **properties.ControlRig="None"**, missingProperties[]. Компонент isRegisteredtrue/isTemplatefalse/exact owner подтверждены. HeadRig transform/relative scale0.25 прочитаны native inspection; это не initialized rig instance.

Следовательно, хранящийся pointer отсутствует в момент чтения. Live bIsAdditive прочитать не с чего; **режим остаётся UNKNOWN**, не false по default/CDO. Никакого `GetControlRig()`/SetupControlRigIfRequired/initialize/solve/refresh/realtime/PIE/setters не вызывалось. Причина/момент отсутствия instance не установлены; это не доказательство, что rig никогда не создавался или что прежние cached mesh bones неверны. MappedElements metadata может существовать независимо от instance; прошлые144 entries не подтверждают current resolved runtime mapping.

Read-only путь на существующем объекте исчерпан до появления instance. Для дальнейшего actual-mode/mapping исследования нужна **отдельно разрешённая инициализация на isolated owned preview** с учётом lifecycle callbacks/registration/mesh update/cleanup, либо чтение уже существующего instance после независимого пользовательского действия. Не запускать пользовательскую PIE и не создавать rig молча ради getter. Новых тестов/кода движка/ассетов/rig graph edits/сохранений нет.

## Source-only найден supported reflection путь и опасный getter

Прочитаны `ControlRig/Public/ControlRig.h:749–754,815–818`, `ControlRig/Public/ControlRigComponent.h:108–115,671–672`, `ControlRig/Private/ControlRigComponent.cpp:298–301` и plugin source `Plugins/EngineWire/Source/EngineWire/Private/Domains/Environment/Inspection/McpEnvInspectProps.cpp:41–104`. Никаких live Unreal calls/tests/build/изменений engine/plugin/assets.

**Важная поправка к Python docstring:** `GetControlRig()` не обязательно чистое чтение: native body вызывает `SetupControlRigIfRequired()`. Поэтому отсутствие его вызова в предыдущем preflight сохранило scope; нельзя вызвать getter ради additive read без понимания setup path/нового разрешения на возможную инициализацию.

Уже хранящийся component pointer `ControlRig` — private `UPROPERTY(transient)`. Его чтение через reflection по точному компоненту потенциально позволяет получить путь существующего объекта БЕЗ GetControlRig/setup. `bIsAdditive` — protected `UPROPERTY()`, а `IsAdditive()` возвращает именно его, без UFUNCTION. Поэтому отсутствие Python метода не означает отсутствие отражаемого значения. Аналогично resolved mapped fields `SceneComponent`, `ElementIndex`, `SubIndex` являются transient UPROPERTY, хотя Python get_editor_property ранее их не показал.

Native inspect property dumper фильтрует поля по имени, пропускает deprecated, но не требует editable/Blueprint-visible. Значит, **кандидат последовательности native reads**: exact HeadRig property ControlRig → точный существующий объект property bIsAdditive. Null/missing/unresolvable — остановка, не setup/getter fallback. Это пока только source-supported план: current value/path/loaded-handler parity ещё не проверены. CDO/default additive value не заменяет instance.

MappedElements — массив144 struct entries; экспорт всего массива одной property может снова превысить output limit. Текущий top-level dumper не даёт struct-element field projection по одной записи; нельзя считать propertyNames с guessed dotted path поддержанным API. Нужен отдельно подтверждённый bounded read/subfield contract до чтения resolved destinations/indices. Не чистить/дедуплицировать массив ради удобства вывода и не менять plugin для этого без отдельного scope.

## Последующий read-only preflight additive/mapping — остановка на API gate

Native state PIEfalse/simfalse/shaders0. Первый Python read сформировал слишком большой ответ (gateway RESULT_TOO_LARGE147735chars); это output failure, **не свидетельство невыполнения getters**. Изменяющих вызовов в том скрипте не было. По recovery contract выполнен один компактный read `1C9F6E324B337FD90FF9B9AA5B669F6B`, без повторного solve/создания. Не выводились большие property errors/component references.

Подтверждён API contract `ControlRigComponent.get_control_rig()` — getter hosted rig, но **live getter не вызывался**. `ControlRig.is_additive` отсутствует, additive-related Python names пусты; `get_mapped_elements` также отсутствует. Доступен property `mapped_elements`. Поэтому actual additive/non-additive режим **не установлен**; осмотр остановлен согласно обещанному scope, без guessed call_method/private fallback/инициализации.

Settings: update_rig_on_tickTrue/reset_transform_before_tickTrue/enable_lazy_evaluationFalse. Это настройки, не свидетельство actual tick/solve. Mesh bone indices Sphere1/Circle_0043/Circle_0035/Circle_0057.

Mapped metadata count **144**. Компактный read показал первые12, среди них повторяющиеся bone/transform names; directionOUTPUT/spaceWORLD_SPACE/weight1, transform_index−1. Поля resolved sub_index/element_index через property не exposed. Первые8 имён включают Bone/Sphere/Bone_001/Circle_004/Bone_002/Circle_003/Bone_003/Circle_005, затем повторяются. Это не доказательство144 уникальных mappings/нескольких разных компонентов/двойного применения позы: exact destination identities/offsets и resolved mapping этим compact output не удостоверены. **Не очищать/дедуплицировать mapping автоматически**. История/причина количества не установлены.

Ни live rig getter/solve/refresh/pose changes/realtime/compile/save/tests/asset edits не выполнялись. Нет live additive branch certification или proxy/mesh pose proof. Следующий содержательный scope — native read-only reflection/доступный supported getter режима и resolved mapping, если он существует; отсутствие Python binding нельзя заменить предположением non-additive. Текущая установка/preview не разрешены этим чтением.

## Source-only проверка GlobalSpace: не универсальный обход shear

Прочитаны UE5.6 `ControlRig/Private/Rigs/RigHierarchy.cpp:5092–5147,5156–5253` и `ControlRig/Private/ControlRigComponent.cpp:1590–1704`. Никаких engine edits/build/tests/Unreal calls/новых numerical evaluations.

Для обычного transform element global SetTransform сохраняет поданный FTransform в global cache, помечает его clean, opposed local — dirty; перед этим вызывает PropagateDirtyFlags. Таким образом immediate global assignment НЕ обязан сразу вычислять parent-local matrix. Но при последующем запросе local pose ordinary branch вызывает `Global.GetRelativeTransform(ParentTransform)` и сохраняет LOCAL **FTransform**, не произвольную affine matrix с shear. Multi-parent branch использует другую inverse-constraint логику. Обратное восстановление global ordinary branch делает `Local * ParentTransform` (FTransform). Поэтому точный affine inverse из standalone расчёта и native relative FTransform не взаимозаменяемы при nonuniform scale. Нельзя обещать, что global Set устранил проблему для всей цепочки/последующих invalidations.

TransferOutputs различается по режиму рига:

- additive branch читает `GetLocalTransform`, строит BoneSpaceTransforms и вызывает FillComponentSpaceTransforms;
- non-additive branch читает `GetGlobalTransform`, выполняет rig-space conversion/offset и кладёт mapped transforms в anim proxy StoredTransforms.

Для non-additive режима существует возможный путь передачи непосредственно записанных global targets, не через наш explicit local affine inverse на данном шаге. Это НЕ доказательство сохранности до render: anim proxy consumption/mesh local-component conversion/дальнейшее обновление/scale effects/actual additive mode и mapping ещё нужно удостоверить. Предыдущие diagnostics rig-versus-mesh stale pose остаются актуальны; proxy storage не равен evaluated mesh.

### Уточнённый следующий scope, ещё не выполнен

Не переходить к установке только потому, что eyelid target TRS admitted. Перед transient prototype надо выбрать/проверить фактический non-additive path и resolved mapping; подготовить eyelid→rig-global transforms; затем в отдельно разрешённом bounded scope сравнить target с rig global, actual mesh bones и fixture landmarks ПОСЛЕ эффективного animation update. Потребность global realtime не подразумевается этим source review и по-прежнему отдельно согласуется. Если нужен local path или target/global round-trip теряет согласованность, масштабный/иерархический retarget требует отдельного решения, не скрытой shear projection.

Исходники показывают conditional behavior, а не факт выполнения этой ветки в нынешнем редакторе. Source-to-loaded-binary parity независимо не удостоверялась. Никаких SetTransform/rig solve/поз/материалов/asset saves не выполнялось.

## Source-only quaternion encoder — без Set Transform

В `tools/lapa5_transform_candidate.py` добавлен `encode_quaternion_trs`: admitted TRS matrix → xyzw quaternion candidate. **Не импортирован/не выполнен/не протестирован**; actual transforms сюда не подавались. Engine/plugin/rig/assets не менялись, тестов/Unreal calls нет.

Используются trace/largest-diagonal ветки (включая область около180°), явная нормализация unit quaternion и обратное восстановление column-vector rotation matrix. Round-trip должен укладываться в тот же явный admission tolerance. Примерно orthogonal matrix может не пройти quaternion round-trip даже после TRS admission — это отказ, не автоматическое разрешение «подправить» shear. Re-admission полей dataclass не удостоверяет происхождение/подлинность данных.

Кватернион дан в математическом порядке `(x,y,z,w)`. Нет фактического `unreal.Quat`, `unreal.Transform`, serialization pin defaults или ControlRig вызова. Matrix convention/UE vector rotation equivalence ещё не проверялась реальным вызовом. Parent-local versus rig-global space остаётся метаданными caller; encoder не выполняет coordinate transfer. Sign q/−q не согласовывается по времени: одинаковая orientation не означает temporal quaternion continuity. Fixed module endpoint/три контакта/rig reset/lifecycle этим не решаются. Предыдущий статус «quaternion encoding отсутствует» superseded только для нового pure source candidate.

## Source-only TRS admission перед возможным Set Transform

Добавлен `tools/lapa5_transform_candidate.py` / `decompose_positive_trs`, **не импортирован/не запущен/не протестирован**. Tests/Unreal/rig/engine/assets не менялись. Это чистый math gate, не FTransform encoder/SetTransform call.

В row-major/column-vector notation `A=R*diag(scale)`. Длины столбцов дают positive scale, нормализованные столбцы — rotation basis. Проверяются finite/nonzero scale, pairwise orthogonality и determinant≈+1. При shear/reflection/zero scale — отказ. Нет Gram–Schmidt/polar repair/автоматического flip, чтобы «втиснуть» произвольную affine matrix в TRS. Допуск default1e−10, явно передаваемый в0..1e−5, сохраняется с residuals в результате; larger tolerance не выбрана автоматически для текущих данных.

Нормализованные столбцы при admission tolerance могут быть лишь приблизительно orthogonal: это НЕ exact FTransform/GPU parity. Reconstruction residual проверяет арифметическую обратимость разложения, а не устраняет residual shear. Negative-scale representable FTransform варианты намеренно не поддерживаются, даже если engine технически умеет их хранить. Matrix→Unreal quaternion и source/target transform-space кодирование ещё не реализованы. Выход содержит matrix, не готовый quaternion pin.

Никаких actual bone/parent matrices через gate пока не пропущено. В частности, малая исходная nonuniform scale после target-parent inverse может породить shear: заранее объявлять текущие parent-local результаты поддержанными нельзя. Возможный явный rig-global SetTransform путь тоже должен пройти coordinate transfer/TRS gate, а не обходить проверку скрытым разложением. Установка/compile/solve нового rig отдельно согласуется.

## Последующий source-only review UE5.6: offset не является target transform

Без вызовов Unreal/tests/build прочитаны installed engine source (не изменялись):

- `Engine/Plugins/Animation/ControlRig/Source/ControlRig/Private/Units/Hierarchy/RigUnit_OffsetTransform.cpp:34–44`;
- public `RigUnit_OffsetTransform.h:10–12,40–42`;
- `Engine/Plugins/Runtime/RigVM/Source/RigVM/Private/RigVMFunctions/Math/RigVMFunction_MathTransform.cpp:52–62`;
- `RigUnit_SetTransform.cpp:76–169` в той же ControlRig private hierarchy directory.

Offset unit выбирает computed space по dirty state: обычно CurrentGlobal, но при dirty global читает CurrentLocal. Затем читает **предыдущий current transform**, делает MakeAbsolute(OffsetTransform,PreviousTransform) и записывает в ту же выбранную space. MakeAbsolute в UE source задаёт `Global = Local * Parent`, нормализуя rotation. Здесь аргумент Parent — previous transform самой кости, НЕ непосредственно transform её hierarchy parent. Имена переменных GlobalTransform в unit не являются доказательством неизменно GlobalSpace.

Следовательно, подстановка полного parent-local target в OffsetTransform повторно скомпозирует трансформ. Нельзя считать его обычным SetLocalTransform, вывести корректную поправку одним вычитанием позиций или полагаться на graph visual label. Математическая column-vector affine convention наших candidates отличается от UE notation `Local * Parent`: переносить matrix multiplication order в граф буквально нельзя. Exact behavior actual RotateClaw node дополнительно требует подтверждения его script struct; source review данного native unit не доказывает, что loaded asset node именно этого типа.

### Рекомендуемый путь следующего изолированного прототипа — явный Set Transform

Для **новой отдельно согласованной копии**, не редактирования текущего installed rig, рассмотреть явный full-target путь:

1. Исходные zero-pose transform + fixed-P₀ correction + orbit → full target affine.
2. Явно выбрать LocalSpace с соответствующим target-parent inverse ЛИБО GlobalSpace после полного eyelid→rig coordinate transfer. Rig GlobalSpace — не world-space.
3. `Set Transform`, Item=bone, bInitial=false, Weight1, с отдельно выбранной children-propagation policy. Source показывает, что при Weight1 Value не смешивается с PreviousTransform; Space выбирает SetGlobalTransformByIndex либо SetLocalTransformByIndex.
4. Старый RotateClaw offset не должен дополнительно выполняться для тех же bones в этой ветке. Не получать target от уже смещённого предыдущего кадра.
5. Проверить representability affine как FTransform (rotation/scale без незаявленного shear), identity/parent constraints/порядок обновления/mesh transfer. Не изменять initial/reference/bind transforms ради коррекции.

Это **предложение архитектуры**, не installed graph plan/node creation authorization. Нет нового rig copy, graph mutations, native setters, decomposition implementation, solve или pose proof. Initial reset/ControlRigComponent lifecycle/actual weights/runtime callback side effects остаются отдельными условиями. Путь SetTransform упростит контракт полного target, но сам по себе не доказывает поддержание контакта с GPU WPO века или отсутствие коллизий когтей.

Отдельно разрешённый read `6CBB0EFD4CE3AEE1F2CE22BC549EDEB3`. Native state: PIEfalse/simfalse/shaders0, `/Game/ThirdPerson/Lvl_ThirdPerson`. Прочитаны asset `/Game/BeholderPrototype/CR_Lapa5_Head`, initial hierarchy transforms и graph pin defaults/links. Ни solve/update/pose setters/compile/save/tests, ни candidate/validator imports не выполнялись; Python не писал отдельного receipt. Полный JSON в tool output.

## Наблюдаемые цепочки first-parent

|Claw / bone|First parent|Следующий first parent|
|---|---|---|
|0 / Circle_004|Bone_001|Bone|
|1 / Circle_003|Bone_002|Bone|
|2 / Circle_005|Bone_003|Bone|

Read API `get_first_parent` возвращает только первого родителя. Multi-parent constraints/weights этим не инвентаризованы. Не выдавать first-parent цепочки за сертификат единственного эффективного родителя. Нет чтения фактически оценённой runtime pose или её свежести.

Initial global родительских Bone_001..003 имеют translation около Sphere center `(0,1.6101648725452833e−5,3.5762786865234375e−6)` в rig coordinates, но **разные rotations** и scale≈100. Bone root translation `(0,1.6101648725452833e−5,−98.83121490478516)`, scale100. Поэтому использовать identity parent или только scale division нельзя. Значения initial, не automatically target transforms. Параметры current component rig→eyelid из другого read не удостоверяют один общий snapshot.

## Execute links и входные данные

По связям ExecutePin:

`Solve → RotateClaw0 → RotateClaw1 → RotateClaw2`.

Все3 RotateClaw.Item соответствуют bones в таблице; Weight default1 без source link, bPropagateToChildren defaultTrue. Структурные defaults OffsetTransform сами по себе НЕ представляют effective transform: Rotation{i}.Result подключён к RotateClaw{i}.OffsetTransform.Rotation, PivotOffset{i}.Result — к .Translation. Список graph.get_nodes — не execution order; вывод сделан по ExecutePin connections.

Pure цепочки для каждого i:

`GetClaw{i}.FloatValue → Angle{i}.A`, factorB=`π/2`;

`Angle{i}.Result → Rotation{i}.Angle`;

`Rotation{i}.Result → RotatedPivot{i}.Transform` и `RotateClaw{i}.OffsetTransform.Rotation`;

`RotatedPivot{i}.Result → PivotOffset{i}.B`;

`PivotOffset{i}.Result → RotateClaw{i}.OffsetTransform.Translation`.

PivotOffset.A и RotatedPivot.Vector содержат прежние sphere-center bone-local pivots. Это подтверждает наблюдаемую форму orbit graph, НЕ исполнение/точную UE-композицию внутри RotateClaw unit. На данном шаге node script-struct/native execute semantics не читались. Нельзя напрямую заменить OffsetTransform полным target parent-local transform из нового math adapter.

## Что это уточняет для подключения

1. Real parent identities теперь известны как first-parent observations, их не нужно угадывать.
2. Целевой parent-local transform и существующий orbit OFFSET — разные контракты. Выбор нового SetTransform пути либо правильной offset composition требует отдельного source review native unit.
3. Не вставлять closed delta после каждого solve как накопительный сдвиг. Reset/initial-pose policy и propagation нужны для сохранения исходной геометрии и обновления mesh.
4. Существующий graph не содержит новой shared-P₀/R27 коррекции. Ни parent/child transforms, ни material/rig graph этим чтением не менялись.
5. Перед реальным применением нужны parent constraint inventory и целевой порядок обновления; skin/child weights/material contact/коллизии не проверены. Тесты остаются запрещены без отдельного запроса.
