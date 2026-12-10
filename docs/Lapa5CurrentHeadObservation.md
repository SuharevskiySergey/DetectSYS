# Существующая голова: текущий статический вид

## Статическое раскрытие когтей: остановлено на preflight

Пользователь разрешил одну временную открытую Control Rig позу и снимок с восстановлением, с условием «если нельзя надёжно восстановить позу, ничего не применять». Прочитаны только Python API docstrings текущего HeadRig и BP-поля (execution273C2E7F41408356F1B760BDBE040906). Никакие setter/update/rig evaluation не вызваны, MID и камера не менялись, снимок не сделан.

`ControlRigComponent.update(delta_time=0)` документирован как «Updates and ticks the rig», не чистое применение трёх значений. У текущего компонента есть on_pre_forwards_solve/on_pre_update и прочие delegates; ранее прочитанный EventGraph головы на OnPreForwardsSolve переписывает Elapsed/Opening/EyelidPosition и Claw0..2Position/контролы. Поэтому set_control_float затем component.update нельзя считать изолированной статической позой: значения могут перезаписаться, затронув дополнительное состояние. Delta0 не исключает callback/чтение WorldDeltaSeconds в BP. Это риск, выявленный по API/графу, а не выполненный runtime опыт.

Прочитано Opening/EyelidPosition/Claw0..2Position0, Elapsed349198.03125,DemoStartTime0. Полного snapshot/доказанного восстановления rig hierarchy/mapped mesh/callback state нет. В рамках согласованного fail-closed условия раскрытие НЕ применено. Не отключать delegates, не менять BP-состояние и не обходить callback новым rig API без отдельного решения. Возможное более безопасное направление — изолированный preview без gameplay callback, но его создание/настройка пока не разрешены и не выполнены.

## Позднейшие две разрешённые MID-позы с боковым смещением

Отдельно разрешены только Opening текущего transient MID1/0.5, два снимка и восстановление0/камеры. Выполнено без изменения Blueprint-переменных, когтей, rig, mesh/assignment, без игровых вызовов/PIE/compile/save/spawn.

- `Saved/Screenshots/Lapa5HeadSide_515751cf_open.png`
- `Saved/Screenshots/Lapa5HeadSide_515751cf_half.png`

Оба1484×862/shadersCompiling0/non-realtime warning. Камера(-297.4594201,649.1198108,236.5507323),pitch86.37391146/yaw179.7510099/roll≈0. Изображения просмотрены: край/видимая площадь открытия реагируют на параметр; при1 видна большая бежевая поверхность внутри, при0.5 отверстие меньше и заметна круговая линия на красной оболочке. Небольшой зелёный фрагмент виден под крупной треугольной геометрией когтя, но большая часть глаза остаётся заслонена. По этим снимкам нельзя принять свободный обзор или отсутствие пересечений; природа круговой линии не установлена.

Opening возвращён0, камера восстановлена, session key удалён; readback шести BP-полей совпал с baseline (Opening/EyelidPosition/Claw0..2Position0,Override−1). Restore executionId848E005742181A5FC3B2A5AAB957C427. Это прямые static material poses, не тест runtime передачи EyelidPosition/callback. Дополнительного material-inspection после restore не делалось; setter завершился success. Новых hash гарантий нет.

Initial read8F69806144BDCC316D40EB8C7C090CAE остановился до изменения параметра/камеры: MaterialEditingLibrary getter принимает MaterialInstanceConstant, не MID. Штатная material inspection подтвердила исходный Opening0, recovery использовала это значение, не повторяла несовместимый getter. Begin execution515751CF42800992E24875AC54EF78C4. Дальнейшие позы/движение когтей/preview отдельно разрешать.

## Разрешённый снимок после instance-замены

Выполнен один capture `Saved/Screenshots/Lapa5HeadAfterOverride_90d8a06e.png` с тем же ракурсом,1484×862/shadersCompiling0, viewport-not-realtime warning. Перед capture чтение подтвердило geometric MID и неизменные Opening/EyelidPosition/Claw0..2Position0,Override−1. Только камера временно перемещалась, восстановлена executionId81D6B12E4085659596868594DEA4F000, session key удалён. Без новых material assignments/поз/игровых вызовов/spawn/compile/save/PIE.

Изображение просмотрено: закрытая красная поверхность, спереди по-прежнему треугольная геометрия когтя; глаз не виден. В этой закрытой заслонённой позе замена материала не даёт достаточного визуального различия для приёмки открытого кругового отверстия. Не считать снимок проверкой opening>0, всех когтей/пересечений/анимации или постоянного исправления. Новых снимков/поз без отдельного разрешения не выполнять.

## Позднейшая разрешённая замена ТОЛЬКО текущего override

Пользователь отдельно разрешил instance-only замену слота0 на transient MID от M_Lapa5_EyelidGeometry, Opening0/MaxApertureRadians1, без save/compile/PIE/снимков/игровых вызовов/позы когтей. Выполнено: текущая head.Eyelid теперь использует `MID_M_Lapa5_EyelidGeometry_0`. Независимое material inspection подтвердило parent/baseMaterial M_Lapa5_EyelidGeometry, BLEND_Opaque/twoSided=false/Opening0/MaxApertureRadians1.

Assignment readback=true, mesh и шесть полей Opening/EyelidPosition/EyelidOverride/Claw0..2Position неизменны.6 защищённых saved файлов (head BP/leg BP/CR/shell/geometric material/map) совпали по SHA до/после. Receipt `Saved/Lapa5CircularInstanceOverride_32bee9fec2fe423ba3ea7a17b1e1ce83.json`, success executionIdBE3196674C833CE00D3148BF69780456. Уровень/ассеты не сохранялись; dirty flags не сбрасывались. Это только состояние существующего editor instance, не постоянное устранение причины старого MID и не гарантия сохранения после reload/reconstruction/PIE. Визуальная приёмка после замены не выполнялась.

Первая попытка0837EF63459C492757100E984965700C завершилась AttributeError на отсутствующем MaterialInstanceDynamic.create **до назначения**; штатный readback подтвердил старый override. Исправленная recovery использовала уже известный component.create_dynamic_material_instance(0,parent). Не скрывать эту ошибку как first-attempt success. Старые наблюдения masked override ниже исторические, superseded только для текущего material slot после замены.

## Последующее разрешённое чтение источника расхождения

В tools не найдено явное назначение M_EyeLid_Prototype; это не аудит всей истории/editor scripts. Затем отдельно разрешены Construction Scripts/HeadModule template/current overrides без исправлений. Выполнены только штатные read capabilities:

- UserConstructionScript головы и лапы: по1 entry node,0 links; явного назначения материала в этих двух графах нет.
- Текущий child.Eyelid.StaticMesh — SM_Lapa5_EyelidShell (геометрическая оболочка уже назначена). `OverrideMaterials[0]` явно содержит старый masked MID_M_EyeLid_Prototype_0. Расхождение локализовано в material override текущего компонента, а не в подмене mesh.
- HeadModule class template: ChildActorClass=BP_Lapa5_Head_C, ChildActorTemplate=null. На текущем HeadModule те же класс и ChildActorTemplate=None. Отдельный ChildActorTemplate со старым материалом в этих чтениях не обнаружен.

Таким образом, в прочитанных Construction Scripts нет явного setter, а на существующем Eyelid есть старый override. **Кто и когда создал MID не установлено**: отсутствие в двух графах не исключает другие editor/runtime пути или сохранённое/восстановленное состояние. Не объявлять это доказанным stale instance и не обещать, что reconstruction/PIE автоматически исправят его. Реконструкция, компиляция, смена материала, игровые вызовы, save, PIE, новые снимки не выполнялись.

Следующее решение — отдельно согласовать способ исправления текущего override (только конкретный instance либо источник его создания), если пользователь хочет менять состояние. Read-only локализация сама по себе такое изменение не разрешает.

Отдельно разрешены поиск экземпляра/чтение компонентов и один снимок без изменения позы, игровых вызовов, spawn/compile/save/PIE/motion; менялась только камера, затем восстановлена.

Найден BeholderLeg_Demo, его HeadModule.ChildActor указывает на `/Game/ThirdPerson/Lvl_ThirdPerson.Lvl_ThirdPerson:PersistentLevel.BP_Lapa5_Head_C_UAID_10FFE0113390B81203_1891174243`. Чтение существующего объекта: Opening0/EyelidPosition0/EyelidOverride−1/Claw0..2Position0. Есть Eyelid/Iris/Pupil/HeadMesh/HeadRig.

## Существенное расхождение template/instance

В отличие от ранее прочитанного BP template с M_Lapa5_EyelidGeometry, текущий instance.Eyelid.material0 — `MID_M_EyeLid_Prototype_0`. Штатная material inspection подтвердила parent/baseMaterial `/Game/BeholderPrototype/Materials/M_EyeLid_Prototype`, BLEND_Masked/twoSided=true/Opening0. Это реальное наблюдение текущего editor instance, не вывод только по имени MID. Источник расхождения (старый editor instance/override/инициализация) не установлен. Не считать template inspection доказательством использования геометрического материала всеми экземплярами. Никакого автоматического исправления/reconstruction/recompile/переназначения не было.

Снимок `Saved/Screenshots/Lapa5CurrentHead_7db9f3d4.png`,1484×862, shadersCompiling0, viewport-not-realtime warning. Изображение просмотрено: красная закрытая поверхность, спереди крупная треугольная геометрия когтя; радужка/зрачок с этого ракурса не видны. Это не открытая поза и не оценка свободного обзора/пересечений за ход или доказательство числа видимых когтей. Поза намеренно не менялась.

Камера сохранена перед перемещением и восстановлена (executionId4DFA1DE141952E924F90D9AE63389123); session key удалён. Никакие акторы не создавались/не уничтожались, игровые setter/callback не вызывались, ассеты/уровень не сохранялись. Нового file-hash snapshot нет, поэтому неизменность всех файлов по SHA здесь не заявляется.

Одна начальная попытка чтения завершилась AttributeError: UE Python ChildActorComponent не предоставляет get_child_actor. Ошибка произошла до изменения камеры/создания session state. Recovery: штатная component inspection прочитала ChildActor path, затем Python read использовал точный existing object. Никакого повторения отсутствующего API или запуска gameplay не было. Успешное чтение executionId7DB9F3D44F6E114F9CE8B380AAC7DFE9.

Дальше имеет смысл отдельно согласовать read-only локализацию источника masked MID в графах/назначениях, а не менять позы или материал вслепую. Новые игровые вызовы/preview/PIE/asset edits этим наблюдением не разрешены.
