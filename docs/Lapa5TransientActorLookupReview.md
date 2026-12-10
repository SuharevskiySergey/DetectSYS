# Почему find видит transient preview, а add_component — нет

## Отдельно разрешённая ОДНА проверка компонента — успешно

Пользователь явно принял для этого узкого scope контракт bTransient=true без независимого actual-flag readback, включая reconstruction/глобальные editor-уведомления. Один обычный Actor создан transient, через gather/exact actor handle/AddNewSubobject(null BlueprintContext) добавлен ОДИН пустой SceneComponent. Никаких rig/mesh poses/снимков/full suite/повторов.

Native `inspect.get_component_details` по полному component objectPath успешно прочитал isRegistered=true,isTemplate=false,точный ownerPath. Python owner/outer совпали с owned actor. Таким образом подтверждена регистрация одного SceneComponent на этом actor; НЕ4-компонентная сборка StaticMeshActor, не mapping/controlrig/render readiness и не выполнение draft builder.

Exact owned actor удалён, session key удалён, camera не менялась; saved map SHA до/после совпал, уровень не сохранялся/dirty flags не сбрасывались. Receipt `Saved/Lapa5ComponentProbe_836ff2d478324072ab9b304516c80836.json`, stage cleaned. Creation execution1E01B94D44922ABBCA4EC9BD3F2BD087,cleanup9CE52D25451917301E49DD9F7626BDBA. Новая голова/лапа/ассеты не изменялись намеренно; hashes всей головы в этом scope не снимались. Существующие reconstruction/editor listeners не объявляются side-effect-free.

Transient requested/source-contract остаётся отличным от actual flag readback=null. Согласие относится к этой одной проверке, не blanket grant новой сборки/preview. Следующий возможный scope — отдельно разрешённая сборка4 компонентов, проверки native registration каждого, callback isolation/mapping, один solve и кадр с cleanup; он ещё не выполнен/не разрешён.

## Source-only readback регистрации и граница transient guarantee

`Plugins/EngineWire/Source/EngineWire/Private/Domains/Environment/Inspection/McpEnvInspectComponent.cpp:31–48` описывает component readback: componentPath/classPath/isRegistered=Component->IsRegistered()/isTemplate/ownerPath. Комментарий81–83 допускает прямой Actor.Component objectPath. Это кандидат независимого native readback регистрации без отсутствующего Python is_registered. До нового preview следует отдельно уточнить live capability contract/резолвер прямого component path; наличие helper в source не доказывает успех на transient component через загруженный мост.

`UE5.6 EditorActorSubsystem.cpp:129–138` явно формирует NewObjectFlags=RF_Transactional и добавляет RF_Transient при bTransient, передавая flags в placement. Прежний owned shell lifecycle действительно передаёт True. Это подтверждение source-контракта создания, **не независимый замер actual flags** после SubobjectDataSubsystem reconstruction. Component itself создаётся RF_Transactional, не считать автоматически имеющим RF_Transient из-за transient owner.

Не отключать transient gate и не писать flags_verified=true по одному аргументу spawn. Возможный будущий отчёт должен различать transient_requested/source_contract и transient_readback; второй пока отсутствует. Нового native flag-reader в этой задаче не добавлено; engine/plugin правки/сборки не выполнялись. Только поиск/чтение файлов, без editor calls/tests/создания/регистрации/solve.

## Разрешённое чтение оставшихся bindings

Один read-only docstring preflight execution`1F45B84045FC9016316C0A8DDB072D50` подтвердил get_associated_object(data),is_handle_valid(handle),Object.get_world/get_outer,ActorComponent.get_owner,UnrealEditorSubsystem.get_editor_world. Это проверка наличия/сигнатур, не исполнения getter на handles или успешного ownership admission.

Недоступны Object/Actor.get_flags/has_any_flags/get_object_flags,ActorComponent.is_registered; ObjectFlags-related имён в unreal namespace не найдено. Не вызывать их вслепую и не заменять отсутствующую регистрацию проверкой одной лишь принадлежности actor component list. Нужен отдельно подтверждённый read path (например, контракт штатной component inspection), либо явно обоснованная гарантия lifecycle с независимым readback. Пока transient/registration gates открыты и preview не запускать.

В этом preflight не импортировались сборщики, не вызывались gather/add, создание UObject, reconstruction, setters, rig, tests, compile/save/screenshots. Source draft не считается проверенным этим чтением.

## Source-only creation adapter draft

Подготовлен `tools/lapa5_preview_component_creation.py`: один attempt на4 компонента через SubobjectDataSubsystem, null BlueprintContext, native StaticMeshActor identity/path/current-world checks; fresh gather перед каждым add, new component identity и прежние components проверяются после reconstruction. Возвращает references по ролям, а не обещает конкретные component names. Ошибка может произойти после mutation — повтор add запрещён, caller обязан cleanup exact owned actor.

**Не импортирован/не выполнен/не протестирован**, не подключён к preview entrypoints. Python bindings world access/params/handle helpers не подтверждены целиком. Не добавлена runtime-проверка RF_Transient: actor должен поступать из owned transient lifecycle, а перед исполнением нужно отдельно проверить доступный binding flags/registration и гарантировать это предусловие. Наличие native class/world guards не заменяет transient guarantee.

Существующий assemble_and_evaluate ожидает PreviewIris/PreviewPupil/PreviewMesh/PreviewRig по именам; новый draft возвращает role→reference, поэтому до интеграции необходимо заменить name lookup на эти exact references. Не запускать оба draft как готовый pipeline. Делегаты, mapping/инициализация и render readiness по-прежнему требуют отдельного preflight/проверок;4 регистрации сами по себе не являются успешной сборкой головы. Никакого editor add/reconstruction/solve не выполнялось.

## Source-only уточнение GetAssociatedObject

Прочитан `SubobjectDataBlueprintFunctionLibrary.cpp:22–57`: функция сначала пытается найти component instance через root actor, но при неуспехе имеет fallback к Data.GetObject(), включая Blueprint→CDO. Следовательно, рекомендация в docstring не заменяет независимых проверок exact instance ownership.

Подготовлен неподключённый helper `tools/lapa5_preview_component_handles.py`: проверка valid handle, выбор единственного actor handle по identity/is_actor, проверка component type/owner/outer/наличия в component list owned actor. Не выбирает handles[0], не ищет по имени, не создаёт/регистрирует компоненты. **Не импортирован/не выполнен/не протестирован**; get_associated_object/is_handle_valid bindings и остальные методы в этом helper ещё не проверены в редакторе. Это не подтверждение регистрации/render readiness или отсутствия template во всех случаях, а proposed refusal guards. Создание через AddNewSubobject по-прежнему не реализовано и не запускалось.

## Отдельно разрешённый Python API preflight после restart

Read-only execution `F04E1E7040CD7D77EFA833BBB3709889` успешно прочитал docstrings, не вызывал gather/add/rig. Доступны unreal.SubobjectDataSubsystem, AddNewSubobjectParams и SubobjectDataBlueprintFunctionLibrary. Подтверждены Python signatures k2_gather_subobject_data_for_instance(context), add_new_subobject(params)→(handle,fail_reason), find_handle_for_object(context,object_to_find,bp_context=None). Params expose blueprint_context/new_class/parent_handle/conform_transform_to_parent/skip_mark_blueprint_modified. Binding presence не означает successful transient component registration.

Docstring get_object предупреждает deprecated: Use GetAssociatedObject, чтобы не вернуть template вместо instance. В будущей реализации нельзя использовать deprecated get_object как доказательство exact instance ownership; binding get_associated_object ещё не прочитан/не вызван. Не выполнять add, пока exact handle/instance checks не подготовлены.

Текущее состояние также прочитано без mutation: PIE=false, прежний child head существует, mesh SM_Lapa5_EyelidShell, **снова старый MID_M_EyeLid_Prototype_0 с masked parent M_EyeLid_Prototype**, все Opening/EyelidPosition/ClawPosition0,Override−1. Прежняя transient instance-only geometric замена сейчас НЕ действует. Почему/когда override вернулся после перезапуска не установлено; не заявлять reload как доказанную причину. Повторной замены не делалось.

Нет spawn/components/reconstruction/rig eval/material changes/screenshots/tests/compile/save. Новая попытка preview всё ещё не разрешена: предоставлен только scope чтения API/состояния.

## Последующий source-only поиск API по прямой ссылке

В UE5.6 найден публичный кандидат `USubobjectDataSubsystem`:

- `Engine/Source/Editor/SubobjectDataInterface/Public/SubobjectDataSubsystem.h:137–145`: BlueprintCallable `K2_GatherSubobjectDataForInstance(AActor* Context,...)` принимает actor reference, без поиска по имени.
- Там же33–56/191–199: AddNewSubobject принимает ParentHandle/NewClass/BlueprintContext; null BlueprintContext предназначен для instance. Но cpp888–897 может вывести BP context из handle, если actor root невалиден — нельзя слепо брать произвольный handle.
- `.../Private/SubobjectDataSubsystem.cpp:997–1083`: instance-ветка находит ActorInstance, создаёт component с ним как Outer, делает attachment, AddInstanceComponent/OnComponentCreated/RegisterComponent. RF_Transient фильтр GetAllLevelActors здесь не участвует.
- **Побочные действия:** cpp1096–1118 вызывает RerunConstructionScripts, BroadcastInstanceChanges и OnNewSubobjectAdded broadcast. Это не «чистая регистрация» и не доказанно нулевые глобальные editor side effects.

Actor.AddComponentByClass в Engine/Classes/GameFramework/Actor.h помечен DO NOT CALL MANUALLY/Blueprint internal. Не предлагать вызывать его через call_method как поддерживаемый обход отсутствующей Python-функции.

Пока SubobjectDataSubsystem **не вызывался**, Python binding/точные доступные свойства/создание на transient instance не проверены. Никаких новых actor/components/rig evaluation/tests. Исходники engine/plugin не менялись.

## Уточнённый будущий scope

Перед новой попыткой отдельно разрешить read-only binding preflight, затем (если согласовано) только instance add на ОДНОМ новом обычном transient StaticMeshActor, без Blueprint class и без правок существующей головы. Проверять handle identity/actor root перед каждым add, BlueprintContext=null; компоненты добавлять до назначения rig class. Учитывать, что reconstruction/editor broadcasts всё равно происходят. При изменении identity/root/класса, невалидном handle или неожиданном callback — остановиться и удалить только owned actor. Полноценную rig assembly/однократный solve/снимок разрешать как явную часть scope, не считать публичность API runtime validation.

Это возможный следующий путь, не успешный preview и не гарантия полной изоляции editor listeners. Если требуются именно нулевые reconstruction/broadcast, данный API не подходит; понадобится иной поддерживаемый путь либо отдельно согласованное изменение моста.

Source-only разбор без новых Unreal calls, сборок, тестов, spawn или изменений plugin/engine.

## Цепочка исходников

1. `Plugins/EngineWire/Source/EngineWire/Private/Domains/ControlActor/McpActorQuery.cpp:59–73`: HandleControlActorFindByName выбирает editor/PIE world и использует прямой TActorIterator. В этой цепочке нет фильтра RF_Transient.
2. `.../McpActorComponents.cpp:28–32`: HandleControlActorAddComponent вызывает FindActorByName и отказывает ACTOR_NOT_FOUND до создания компонента.
3. `.../McpActorLookup.cpp:26–35`: editor-ветка FindActorByName получает кандидатов из UEditorActorSubsystem::GetAllLevelActors(). Точное имя/метка/path сравниваются лишь после этой фильтрации. Поэтому замена label на точное имя в нашей recovery не могла включить отфильтрованный actor.
4. `C:/Program Files/Epic Games/UE_5.6/Engine/Source/Editor/UnrealEd/Private/Subsystems/EditorActorSubsystem.cpp:367–389`, особенно384: GetAllLevelActors явно требует `!Actor->HasAnyFlags(RF_Transient)` в editor world.

Это конкретный source-level механизм, согласующийся с наблюдённым find-success/add-ACTOR_NOT_FOUND для preview, созданного bTransient=true. Не проблема обязательного componentName и не основание снимать transient flag. Соответствие прочитанных plugin/engine исходников загруженным DLL в этой задаче независимо не удостоверялось; новый reproduction не запускался.

## Безопасная граница будущего решения

Не менять глобальный FindActorByName без аудита callers: им пользуются также mutation/delete операции, и расширение его области поиска изменит их поведение. Не переходить к fuzzy lookup и не выбирать произвольный похожий актор. Не снимать RF_Transient ради обхода: это ослабляет исходный scope временного preview.

Возможные отдельно согласуемые пути:

- Узкий exact-world-object-path lookup для add_component, с явным разрешением transient target, проверкой editor world/class/identity и отказом от fuzzy/asset-load fallback. Это потребует plugin source change/build/install/проверок — **ничего из этого сейчас не разрешено/не выполнено**.
- Поддерживаемый editor API регистрации компонентов по точному owned actor reference, без name lookup. Его наличие/контракт ещё нужно найти; голый Python new_object без доказанной регистрации/ownership не считается готовым решением.

Рекомендация: сначала source-only найти второй путь, чтобы не перестраивать мост ради одного preview. Никаких новых preview attempts или engine/plugin правок этим документом не разрешено.
