# Веко от плоскости креплений: неустановленный shader draft

Source-only предложение непрерывного по позициям thickness transition: `Lapa5ClosureTransitionCandidate.md`. При d26 inner sphere закрывается, далее предлагается коническая (не плоская) стенка до outer circle; требует отдельного принятия формы/нормалей/frame/contact policy. Не реализовано/не запущено/не внесено в preview material. Не выдавать обычный clamp acos за утверждённую политику.

## Отдельно разрешённый static shell preview: open/closed ×2 ракурса

Сессия `bbbe52fb201a483ab0ab743dd05c4ddd`: один transient StaticMeshActor shell, scale3, location(0,0,4000), collision/ticks off, mcp.placement.ok. Новый материал назначен ТОЛЬКО temporary shell MID. Центр0 — явное соглашение shell-only demo. Open plane normal+Z/d=27*cos(1)=14.588162258439773 согласована с синтетическими3 контактами R27, НЕ с текущими реальными когтями; closed явная команда1, plane параметры не менялись. Rig/когти/глазное яблоко в preview не создавались/не двигались.

Снимки `Saved/Screenshots/Lapa5Plane_bbbe52fb_{open,closed}_{front,side}.png`,1484x862/shadersCompiling0. Front смотрит вдоль−Z на aperture; side — наклонный боковой. Open: круговой проём и внутренняя оболочка видны. Closed: на обоих ракурсах видимой апертуры нет, поверхность закрывает проём. На side closed заметна слабая линия поверхности; причина не установлена, не считать topology/artistic acceptance. Это ограниченное visual observation, не доказательство всех ракурсов/pixel-perfect closure/контакта/коллизий/непрерывного перехода.

Все captures предупреждали viewport-not-realtime; realtime не включался. Owned actor удалён exact reference, камера восстановлена и readback совпал, module session удалена.10 protected saved hashes unchanged (9 исторического helper scope плюс новый preview material); без сохранения карты/ассетов, compile/PIE/новых Python tests. Receipt `Saved/Lapa5ThreePointPreview_bbbe52fb201a483ab0ab743dd05c4ddd.json` (историческое имя reusable lifecycle helper, preview_kind=attachment_plane_shell_only). Существующая голова/старый masked override не менялись. Новые preview/движение/интеграцию отдельно разрешать.

## Последующее отдельно разрешённое создание/компиляция preview material

Создан **только новый** `/Game/BeholderPrototype/Materials/M_Lapa5_AttachmentPlane_Preview`:15 nodes, execution `4F6D13624C4C0C3B7C81CDA6C5765EAA`. Отдельный native compile/save вернул compiledtrue/compileErrors[]/savedtrue. Новый asset сохранён; он НЕ назначен голове/mesh/rig. Builder теперь installed create-only work: **не переисполнять**. Эти результаты supersede UNEXECUTED/UNCOMPILED/no-asset статусы ниже для данной версии shader+preview graph, НЕ означают production replacement.

Graph receipt `Saved/Lapa5AttachmentPlaneMaterial_e8185ab383264e7f9658396477d71d76.json`; compile/hash completion `Saved/Lapa5AttachmentPlaneMaterialCompiled_e8185ab383264e7f9658396477d71d76.json`. После compile11 protected saved-file hashes совпали с before (9 старых assets, карта, старый scalar shader); это не гарантия нулевых in-memory/global editor effects. Shader source SHA256 при создании `2ea8d72364b9b7162d9014b3b90dc89c85cca2826159e958cd34eb9bcec1d330`.

Нет preview/spawn/назначения материала/rig solve/смены позы/PIE/тестов. Существующий masked override не исправлялся. Компиляция не подтверждает видимое закрытие, GPU numeric parity, closed topology/contact или thickness transition. Дальнейший visual preview требует отдельного разрешения; текущий material не замена production века.

## Source-only подготовлен отдельный material builder

`tools/build_lapa5_attachment_plane_material.py` — новый **не импортированный/не запущенный/не протестированный** create-only draft для `/Game/BeholderPrototype/Materials/M_Lapa5_AttachmentPlane_Preview`. Это НЕ созданный material asset. Старый установленный three-point builder не менялся/не запускался.

План графа: PreSkinnedPosition минус SphereCenterLocal → centered position; Custom vertex delta → local-to-world vector → WPO. Дополнительный Custom для normals получает interpolated centered rest position, затем local-to-world/normalize. Центр обратно к delta добавлять не надо: `(target-O)-(rest-O)=target-rest`. Packed UV от исходного mesh. Предполагается равномерный component scale; произвольный nonuniform scale/normal inverse-transpose не решён. Pixel normals остаются аналитическим приближением, не доказательством geometric/GPU parity.

Default CommandedClosed1, SphereCenterLocal0: это тестовое соглашение; будущий preview обязан задать измеренный центр явно. PlaneNormal+Z/PlaneDistance0 — только дефолты графа, не утверждённая поза реальных когтей. В регулярной позе host обязан передать результат расчёта по откалиброванным точкам и проверить весь shell/normal cone. Автоматического host solver/admission в builder нет. Closed mode не blend weight.

Builder отказывает при active game world/существующем destination (saved/loaded/registry), не назначает материал, не меняет позу/риг, не вызывает явный compile/save. Создание/правка material graph может сама запустить shader work; это должно входить в отдельное разрешение исполнения. Сбой оставляет partial asset и receipt, без удаления/повтора; не выдавать отсутствующий файл за отсутствие loaded asset. Protected saved-file hashes записываются до/после, не сертифицируют unchanged in-memory state. Native compilation/readback/save должны иметь отдельный согласованный scope. Пока execution/preview разрешения не запрошены и не получены; тесты/Unreal calls на этом шаге не выполнялись.

## Последующий read-only preflight перед будущим просмотром

Разрешённый осмотр через native inspect: `/Game/ThirdPerson/Lvl_ThirdPerson`, isPIEActivefalse/isSimulatingfalse, shadersCompiling0. Существующая exact head `BP_Lapa5_Head_C_UAID_10FFE0113390B81203_1891174243` найдена: Opening/EyelidPosition/Claw0..2Position0, EyelidOverride−1. Eyelid зарегистрирован, exact owner подтверждён, relative transform identity, collision NoCollision.

`SM_Lapa5_EyelidShell`: LOD0 3378 render vertices/6144 triangles/1 section, Nanitefalse; slot0 указывает `M_Lapa5_EyelidGeometry`. Материал asset opaque/one-sided, Opening0/MaxApertureRadians1, без PlaneNormal/PlaneDistance/CommandedClosed среди показанных параметров. Это старый scalar material, не новый plane draft.

**На фактическом Eyelid компонента остаётся override** `MID_M_EyeLid_Prototype_0`; отдельный material inspect подтверждает parent/base `M_EyeLid_Prototype`, masked/two-sided, Opening0. Поэтому снимок существующей головы не оценит новый draft и даже не показывает material asset из mesh slot. Причина/история override этим чтением не установлены; исправление не выполнялось.

Осмотр не создавал объектов, не менял позу/материалы/камеру/realtime, не вызывал rig solve/compile/PIE/save/tests. Новых гарантий файловых хешей нет. Для будущего просмотра нужен отдельный material adapter к новому HLSL и явно назначенный материал только на owned preview. Live head override не трогать и старые create-only builders не переисполнять. Разрешение на read-only осмотр не включает создание/компиляцию/сохранение материала или preview.

## Последующая отдельно разрешённая проверка CPU endpoint

Один `python -m unittest -v test_lapa5_closed_lid_review` из tools: **PASSED6/6**,0 failures/errors,exit0,0.044s unittest. Без повторов/full suite/Unreal. Supersedes unrun6 ниже только для данного CPU reference/набора. Проверены подготовленные математические случаи; тест faces подтвердил ожидаемое вырождение rim/pole triangles, а НЕ устранение дефекта. Не проверены HLSL compilation/GPU parity/видимое отсутствие просветов/manifold topology/коллизии/контакт когтей/переход закрытия. Шейдер не установлен, ассеты/материал/риг не менялись; прежние plane7/calibration6 не перезапускались и результаты не суммируются. Дальнейшее исполнение требует нового разрешения.

## Подготовка расчётной оценки closed endpoint — без запуска

Добавлены `tools/lapa5_closed_lid_review.py` (отдельная CPU reference только закрытой ветки) и6 случаев `tools/test_lapa5_closed_lid_review.py`. Подготовлены проверки полюса всех долгот, радиусов/конечных координат/нормалей, широтного отображения, схлопнутого rim, вырожденных faces исходного generator mesh и invalid geometry. Модули не импортированы/не выполнены; тесты **не запущены**, не6/6. In-memory генерация произойдёт только при отдельно разрешённом запуске; файлов/ассетов она не пишет.

CPU reference не исполняет HLSL: float64/trig/length отличаются от GPU, invalid geometry здесь вызывает ValueError вместо shader rest fallback. Она не проверяет dispatch CommandedClosed или open branch. Сохранение радиусов на вершинах — не доказательство минимальной толщины между плоскими треугольниками. Схождение boundary в полюс — не raster/visibility certificate, welding/manifold/collision или отсутствие clipping. Тест faces намеренно ожидает дефект zero-area faces, а не выдаёт его за исправленную топологию. Нет проверки движения/контакта когтей.

Предлагаемый exact запуск из tools: `python -m unittest -v test_lapa5_closed_lid_review`, только после отдельного разрешения, без full suite/повторов/Unreal. Старые7/7 и6/6 не покрывают этот reference/test module.

## Последующее source-only добавление commanded-closed endpoint

В HLSL добавлен **кандидат**, не проверенная реализация: `CommandedClosed` принимает строго0 (регулярная плоскость) или1 (явное закрытие), не interpolated weight. NaN/Inf/другие значения не означают закрытие. При1 ветка не читает PlaneNormal/PlaneDistance и не вычисляет плоскость из совпавших точек. Требуются корректные mesh positions/packed UV/frame; host admission всё ещё отсутствует. При ошибке остаётся прежний НЕ closed-safe rest fallback.

Закрытая деформация задаёт `theta=Pi*t`: outer/inner поверхности разворачиваются до полных сфер своих радиусов. Исходная boundary row (допуск угла1e-6 rad) и rim сводятся точно к local+Z, без остаточного `sin(0)` отверстия; противоположный endpoint задаётся точно−Z. Это аналитическое намерение устранить aperture, **не GPU/визуальное подтверждение полного покрытия**. Полюс+Z — фиксированное соглашение кандидата, не утверждённая поза когтей. При фактическом применении радиусы дублированных вершин и их сварка/совпадение также требуют проверки.

WPO не меняет индексы: появляются zero-area triangles у нового полюса, стенка rim вырождается в радиальный отрезок26..27; её normal−Z — только конечный placeholder. Не заявляется manifold/watertight topology, валидность shadow/collision или сохранение claw contact. Когти эта ветка не перемещает. Резкое переключение режима **не решает** переход из плоскости: abs(d)>=26 в регулярном режиме остаётся недопустимым; нет непрерывного thickness/contact transition или принятого соответствия closed landmarks полюсу. До решения этих задач не устанавливать draft как replacement.

Это обновление supersedes прежние утверждения ниже об отсутствии closed branch, но не ограничения/отсутствие интеграции. Исходник не компилировался/не запускался/не устанавливался; тесты не запускались. Прежние Python7/7 и6/6 не покрывают HLSL или это обновление. Старый shader/материал/риг/ассеты не менялись.

## Уточнение пользователя: при закрытии веко ЗАКРЫТО

Утверждён результат: полное закрытие означает сплошное закрытие глаза, без отверстия. Это обязательное состояние, а не ошибка, которую можно представить только отказом plane evaluator. Вырождение плоскости/отсутствие inner-sphere intersection — инженерная проблема перехода, не разрешение оставить дырку.

Для будущей реализации требуется явный closed state с полностью покрывающей глаз геометрией. Он не должен зависеть от normal, вычисленной из совпавших attachment points. Не трактовать произвольную invalid/NaN-команду как пользовательское закрытие; commanded closed и invalid geometry разные состояния. В регулярной открытой/attack позе кромка по-прежнему определяется plane through contacts. Переход thickness/tangent cap и сохранение контакта когтей в closed endpoint требуют разработки; закрытие нельзя заменить статическим return zero WPO, который оставляет rest aperture0.05.

Нынешний HLSL draft **ещё НЕ реализует это closed состояние**; не устанавливать как полноценный replacement. Source-only уточнение, без shader/code execution, editor/asset edits. Обещать shader branch без topology/transition проверки тоже нельзя: требование подтверждено, реализация отсутствует.

`tools/shaders/lapa5_lid_attachment_plane.hlsl` добавлен только как исходник. **Не скомпилирован/не выполнен/не установлен**, Python plane7/7 и R27 calibration6/6 его не покрывают. Старые shader/material/mesh/rig/BP не менялись; новых Unreal calls/tests не было.

## Входы и соответствие требованию

Host получает3 откалиброванные точки R27, вычисляет плоскость и непрерывно ориентированную normal. Custom inputs PlaneNormal/PlaneDistance — представление РЕЗУЛЬТАТА расчёта точек, не новые независимые игровые команды. Все данные должны быть в одной eyelid-local системе; draft предполагает центр сферы в local0. Замеренный малый offset центра не считать автоматически нулём: host должен явно компенсировать его до/после node.

Для каждой вершины radius=length(position), aperture=acos(d/radius). Поэтому outer R27 и inner R26 имеют разные полярные углы, но находятся на одной плоскости dot(n,P)=d. Rim между ними — плоская кольцевая стенка с aperture-facing normal−n. Перенос одинакового aperture на обе сферы не обеспечил бы эту плоскость. Существующая packed-UV классификация outer/inner/rim сохраняется; нужен отдельный host/material adapter, которого пока нет.

Направление +Z переносится в n shortest-arc rotation, без произвольного roll. Около n=−Z этот способ сингулярен и намеренно отказывает; допустимый attack cone/basis continuity ещё не приняты. Ни перенос frame, ни normals/interpolation/float parity не проверены на GPU. Фаза контактов не считывается из UV и не заменяет landmark calibration.

## Намеренно НЕ решённые пределы

Host обязан отказать ВСЕМУ pose до назначения, если abs(d)>=inner radius26: внутренняя сфера не имеет регулярного пересечения. Повернуть вершины outer и оставить inner в rest из-за ветвления shader — не допустимая закрытая поза. Локальный return zero в draft только предотвращает часть invalid arithmetic, но не является безопасным закрытием или целостным topology fallback. Нужна отдельная политика near-closed topology/толщины; ни clamp d, ни уменьшение толщины автоматически не согласованы.

Полный closed случай совпавших3 точек также не определяет plane. Следовательно, этот draft пригоден только как кандидат РЕГУЛЯРНОЙ открытой/attack позы в допустимом диапазоне, не замена всей функции века0..1. Точность контакта ограничена polygonal rim/GPU float/landmarks. Никакой сертификат collision/тканевого стыка/всех фаз не заявляется.

Следующий source-only шаг — host contract для допустимой plane/inner radius/orientation и отказов. Далее отдельно разрешаемые numerical проверки и только потом новый material/preview scope. Не запускать прежние create-only builders и не менять production assets этим текстом.
