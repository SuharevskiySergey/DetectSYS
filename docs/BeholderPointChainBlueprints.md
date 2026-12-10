# Одна секция и лапа из секций — 2026-12-06

По запросу «сделай1 секцию и лапу как набор секций» созданы **два новых
Blueprint**, отдельно от прежних spline/telescope стендов:

- `/Game/BeholderPrototype/PointChain/BP_BeholderSection`
- `/Game/BeholderPrototype/PointChain/BP_BeholderPointLeg`

Оба сохранены, compile/readback `BS_UpToDate`,0errors/0warnings. Статический
Blueprint lint:0findings. **Никаких PIE, тестов, runtime calls, новых level
actors или сохранения уровня не выполнялось.** Это установка графов, не
подтверждение визуальной/численной работы или завершение всей лапы.

## BP_BeholderSection — один повторно используемый модуль

Actor с неизменяемым по масштабу `SectionRoot` и дочерним `Cylinder`.
Mesh `/Engine/BasicShapes/Cylinder`; material существующий
`/Game/BeholderPrototype/Materials/M_Claw_Prototype`; Movable/NoCollision.
Mesh bounds прочитаны:−50…50 по XYZ, длина/диаметр100см, ось цилиндра+Z.

`InitializeSection(Start,End,Maximum,Width,StartingRotation) → Accepted`
принимается один раз после успешного admission. Фиксирует RuntimeMaxLength
и RuntimeDiameter, затем сохраняет точки/длину/полный поворот и применяет
локальный transform к Cylinder. Root остаётся scale1.

`SetEndpoints(Start,End) → Accepted` меняет только торцы; диаметра/maximum
в этом интерфейсе нет. `CanUpdateEndpoints` оценивает те же условия без
изменения формы. Эти функции не вызываются авторингом как диагностика.

- Длина — расстояние между точками, допустимо0…Maximum включительно.
- Середина — Start/2+End/2. Scale=(Width/100,Width/100,Length/100).
- При0: Visiblefalse, длина0/scaleZ0, **предыдущий полный Rotation сохранён**.
  Ни epsilon-длины, ни смещения торцов не добавлено.
- При положительной длине quaternion shortest-arc поворачивает предыдущую
  локальную ось+Z к новому направлению; новый quaternion=delta*previous.
  При `1+dot<=1e−8` отказ вместо произвольной оси поворота180°.
- Admission проверяет положительные конечные maximum/width, конечную длину
  и quaternion исходной ориентации. Это не сертификат всех IEEE крайних
  значений или precision GPU/native Float↔Double conversion.
- `GetEndMount` возвращает EndPoint/LastRotation, без самостоятельного aim.

У standalone секции `BeginPlay` при bAutoInitializetrue вызывает инициализацию
из creation-полей. У экземпляров, создаваемых лапой, bAutoInitializefalse:
лапа сначала прикрепляет Actor, затем явно инициализирует его.

## BP_BeholderPointLeg — композиция секций

Actor с `LegRoot` и дочерним `HeadMount`. **Геометрия секции не копируется**:
`Sections` хранит типизированные ссылки на N−1 Actor класса BP_BeholderSection.
Все секции прикреплены непосредственно к корню лапы с relative identity,
а не вложены друг в друга. Это не схема жёстких труб.

### Параметры создания

|Поле|Значение прототипа|Назначение|
|---|---|---|
|PointCount|11|N≥2, runtime-копия фиксируется при первом InitializeLeg|
|MaxSectionLength|100см|Общий максимум L для всех секций|
|SectionDiameter|10см|Общий диаметр создаваемых секций|
|InitialPoints|пустой массив|Если задан, содержит ровно N локальных точек|
|InitialSectionRotation|0/0/0|Явный начальный поворот секций, включая нулевые|

**100/10 — редактируемые технические defaults, не согласованные финальные
размеры существа.** Начальный identity rotation также не утверждает правило
посадки в сокет корпуса. Разные диаметры поддерживает отдельный section;
сборщик в этой первой версии выдаёт общий диаметр всем секциям.

`InitializeLeg` вызывается при BeginPlay. Если InitialPoints пуст,
подготавливается прямая цепь по local+X с шагом L; иначе берётся заданный
массив. Цикл0…N−2 создаёт section Actor, задаёт Owner=эта лапа, прикрепляет
его и вызывает InitializeSection с Points[i],Points[i+1]. Ошибка сборки
останавливает цикл и очищает собственные уже созданные sections. Повторного
автоматического построения при неудаче нет. PointCount после начала сборки
не перестраивает массив: используется RuntimePointCount.

### Обновление и жизненный цикл

`SetPoints(NewPoints) → Accepted`:

1. Проверяет bReady, N точек и N−1 ссылок на секции.
2. Проверяет валидность каждой ссылки и CanUpdateEndpoints для каждой пары.
   Отказ на этой стадии не изменяет опубликованные Points/форму секций.
3. Только после успешной проверки всех пар вызывает SetEndpoints каждой
   секции, публикует новый Points и обновляет HeadMount.

Публикация — последовательная, без latent узлов, **не atomic render/native
transaction и не rollback гарантия**. Неожиданный отказ на стадии применения
может оставить частично изменённые секции; он сбрасывает bReady и возвращает
Acceptedfalse. Причины/восстановление/внешнее вмешательство ещё не проверены.

HeadMount получает позицию последнего торца и Rotation последней секции.
Он отдельный от масштабируемого Cylinder и наследует rotation даже когда
последняя секция скрыта. На `HeadMount` установлен `HeadModule` класса
`BP_Lapa5_Head`; перенос управления когтями и веком не выполнялся.
Крепление и ограничения описаны в [контракте цепочки](BeholderPointChainLeg.md).

EndPlay вызывает DestroyOwnedSections: только ссылки из собственного массива,
с IsValid и GetOwner==self перед DestroyActor. Затем массив очищается.
Реальный EndPlay/cleanup path не запускался.

## Как пользоваться после отдельного разрешения на запуск

Blueprint находятся в Content Browser → BeholderPrototype/PointChain.
Установка сама не размещала Actor на карте. В редакторе у лапы пока нет
ConstructionScript предпросмотра набора: секции создаются **при BeginPlay**.
Для будущего размещения использовать scale1 (или отдельно согласованный
uniform scale); произвольный nonuniform scale не сертифицирован.
После сборки владелец передаёт в SetPoints весь массив N точек. Функции
создания/изменения числа точек в runtime не добавлены.

IK/контакт с опорой/обычное и аварийное сокращение/скорости/восемь лап/
органическая оболочка/самопересечения/collision/replication не реализованы.
Tick/demo к движению не подключены. Python reference и8 подготовленных тестов
не выполнялись и не подтверждают новые Blueprint-графы.

## Авторинг и сохранность

Receipt и полный readback графов:
`Saved/BeholderPointChainInstalled_9220fcba33b64cb98a9625e8590c0b46/`.
Final asset readback: обе BP UpToDate; graph sizes зафиксированы в snapshot.

При создании секции Cylinder сначала стал root; это исправлено только на
новом asset: добавлен SectionRoot, удалён собственный новый Cylinder с его
продвижением в root и Cylinder добавлен обратно под SectionRoot. Конечная
иерархия readback подтверждена; transient parent-scale warning устранён.
Первый BuildSections batch отказал CLASS_NOT_FOUND из-за сокращённого class
path и целиком rolled back; полный object path исправлен, batch применён.

Старые стенды/навершие/карта не были целями write calls. Однако сравнение
с **прошлым**, не начальным для этой задачи, closed-view receipt показало:
BP_Lapa5_Head отличается (b2635f…→97dcef…), остальные5 saved hashes совпадают.
Время/автор/причина различия не устанавливались; начального шестифайлового
baseline этой задачи нет. Не утверждать «все6 unchanged», не откатывать
старую голову и не объявлять её отличие результатом нового сборщика.
Авторинг завершён без runtime session/modules/callbacks или новой PIE.
