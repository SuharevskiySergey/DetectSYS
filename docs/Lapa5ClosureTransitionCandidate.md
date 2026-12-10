# Кандидат перехода к закрытию: outer contact circle + tapered thickness wall

## Source-only сборка общей predicted geometry: когти → кромка

Добавлен `tools/lapa5_claw_lid_candidate.py`, **не импортирован/не выполнен/не протестирован**, без новых tests/editor/rig/material/assets changes. `propose_claw_lid_geometry` объединяет существующие неподключённые candidates: fixed P₀ calibration +3 axes +3 angles → whole-rigid claw transforms/предполагаемые контакты → plane через эти контакты → expected lid geometry. Отдельных Opening/normal/d игровых входов кромки у этой функции нет.

Для all-zero angles expected closed geometry берётся из постоянной module calibration, не из последнего attack normal. Заданный closed tangent проверяется и в открытой позе. В regular/tapered side reference — calibrated closed direction; degeneracy/неразрешённая tapered policy/несовместимая геометрия отказывают до возврата общего объекта. При default axis alignment1e−12 текущие readback axes по-прежнему требуют отдельного решения численного допуска; здесь larger tolerance не установлена автоматически.

`ClawLidGeometryProposal` явно имеет contact_evidence=`predicted_geometry_only_not_mesh_readback`, dispatch_authorizedFalse. Это не runtime authorization/authentication (dataclass можно вручную сконструировать), а явный scope marker. Expected закрытая геометрия намеренно НЕ проходит через `prepare_closed_pose` с синтетическими targets вместо фактического mesh readback. Для live acceptance по-прежнему нужны реально обновлённые mesh landmarks, которые отдельно проверяются относительно P₀.

Общий immutable return — только согласованность планируемых входов, не atomic rig/GPU publication. Приёмка render contact, деформация rim/normals, траектории finite claws/коллизии/скорости и convergence plane-frame→closed frame отсутствуют. В near-closed участке может сработать plane conditioning refusal, хотя команда ещё не CLOSED; render-safe recovery не реализована и не заменяется rest-WPO. Existing material preview_blockers переносятся как предупреждение совместимости, но пустой список не означает readiness. Нового shader installer/parameter encoder/dispatcher/live caller на этом шаге нет.

Source-only axis numerical contract уточнён в `Lapa5OrbitAxisBinding.md`: orbit proposal теперь хранит actual axis·n₀ residuals и явно выбранный admission tolerance; строгий default1e−12 сохранён. General Rodrigues без axis projection сохраняет сферу для ideal unit axes, но при ненулевом residual орбита не точный меридиан. Ни larger tolerance runtime, ни shader/rig integration/тесты/Unreal на этом шаге не запускались.

Последующий разрешённый current-axis inventory: `Lapa5OrbitAxisBinding.md`, execution3C7441F949D0831EB073CA85604AC7F9. AxisLocal/current initial rotation read, graph factorπ/2 and selected links confirmed; rig/lid rotations agree. Actual transformed axes have z≈1e−8, incompatible with new source orbit strict perpendicular1e−12 at n₀+Z. No numerical repair/gate weakening/solver/test/asset edit performed; actual mesh landmark and shared-P₀ calibration remain unverified.

Source-only audit axis binding: `Lapa5OrbitAxisBinding.md` содержит historical axisRig всех3 bones и отличие от axisLocal. В orbit candidate добавлен неподключённый `axes_from_rig_calibration` с явной proper rotation rig→eyelid и отказом от reflection/implicit repairs. Никаких imports/tests/Unreal/current-axis certification или установки.

## Source-only rigid orbit proposal от единой P₀

Добавлен `tools/lapa5_claw_orbit_candidate.py`, **не импортирован/не выполнен/не протестирован**. Нет новых tests/Unreal calls/rig/shader/assets changes. Это math proposal, не установленный контроллер и не автоматическая калибровка текущего рига.

`propose_claw_orbits(calibration, orbit_axes, angles_degrees)` требует3 явно переданные unit orbit axes через центр O, перпендикулярные постоянному n₀. Знак каждой оси задаёт направление открывания. Настоящие оси надо получить из утверждённой кинематики/rig, этот модуль не выбирает их сам. Углы допускаются только0..90; «один открыт/два закрыты» отказывает, как исключённая пользователем поза.

Для исходной closed-frame вершины каждого когтя:

`V_pose = O + R_i(angle_i)*(V_source + delta_i_closed - O)`.

В proposal сохраняются3 rotation matrices и translations для прямого source→pose mapping, target contacts вычисляются вращением единой P₀. При0° target точно равен общей P₀. Каждая деталь рассматривается жёсткой, но реальные веса skin/bone-scale/иерархия требуют отдельного adapter. Нельзя применять proposal накопительно к предыдущему кадру или дополнительно переносить на delta повторно. Floating arithmetic может слегка отличать transform-applied landmark от явно заданного target — bit-exact physical contact не заявляется.

`closing_angles(start_angles, remaining_fraction)` умножает все углы на общий коэффициент1→0. Ноль коэффициента — общий endpoint; underflow при положительном коэффициенте отказывает, а не выдаётся за закрытие. Эта функция не ведёт время, не гарантирует monotonic scheduling/ограничение скорости и не решает запуск из любой уже вырожденной позы.

Важное ограничение: даже2/3 ненулевых угла не гарантируют три различные/неколлинеарные точки при произвольных осях. Предложенные contacts должны пройти plane admission отдельно. Передавать их как будто это фактический mesh readback нельзя. Модуль не вызывает prepare_contact_pose/prepare_closed_pose, не меняет их и ничего не dispatch. Уникальность endpoint реальных дуг, коллизии finite claws, близость plane normal к n₀ и thickness transition на всём пути не сертифицированы. Исторические radial/closed tests новый orbit модуль не покрывают.

## Source-only связь closed pose с общей калибровкой P₀

`tools/lapa5_attachment_pose_candidate.py`: сигнатура теперь `prepare_closed_pose(calibration, tangent, contacts, *, inner_radius=26)`. Убраны отдельные center/normal/outer_radius аргументы closed pose: они берутся только из `ClosedRimCalibrationProposal`. Калибровка пере-выводится из своих source fields и сверяется с derived target/deltas, чтобы вручную сконструированный inconsistent dataclass не допускался молча. Это validation исходных данных, не применение переносов.

Три переданных contacts сравниваются с одной `calibration.target_contact` P₀; tangent влияет только на roll frame, не меняет closed endpoint. Contacts должны быть фактическими обновлёнными landmarks. Подставить `calibration.target_contacts` вместо readback и объявить rig matched нельзя: provenance/freshness по-прежнему не удостоверяются. Функция не вычисляет P₀ из coincident contacts/last attack normal и не выполняет per-frame radial repair.

Прежняя generic closed signature ниже superseded. По source grep других Python callers нет; новая сигнатура не применялась к Unreal. **Не импортировано/не запущено/не протестировано**, tests не менялись/не запускались, shader/material/rig/assets не трогались. Old installed preview fixed+Z compatibility blocker сохранён для иных calibrated направлений. Сам calibration object пока caller-supplied: постоянная identity/привязка к конкретному навершию не реализована; нельзя менять calibration каждый кадр и считать endpoint зафиксированным на runtime уровне.

Это только единый closed data contract. Публикации material parameters/rig controls нет; реальный контакт, общая калибровка дуг0–90°, collinear/near-closed orientation stability и C0 переход к n₀ требуют отдельной разработки. Наличие общего P₀ само по себе не доказывает, что нормаль промежуточной плоскости стремится к n₀ для любой асимметричной траектории.

## Новое ограничение навершия: CLOSED endpoint один, не произвольный

Позднейшее уточнение пользователя supersedes прежнее предложение выбирать/сохранять наклонённый closed frame после атаки: при заданных дугах когтей0–90° полное схождение должно приходить в одну общую откалиброванную P₀. Направление `n₀=(P₀-O)/R` — часть постоянной калибровки, а не независимо задаваемая команда. Локальная+Z остаётся вероятным направлением по historical zero-pose bone origins, не принятой подменой landmarks.

Source-only `propose_closed_rim_calibration` в `tools/lapa5_claw_rim_calibration.py` теперь готовит общую P₀ и whole-claw deltas, без исполнения/применения. Общая архитектура closed shader input frame может быть сохранена технически, но caller должен передавать только module-calibrated endpoint frame, не текущий attack normal. Existing `prepare_closed_pose`/transition HLSL ещё допускают произвольный supplied frame как generic math contract; они НЕ enforce эту кинематическую привязку и не являются ready host. Нужна последующая связь с module calibration.

Поза «один коготь открыт, два закрыты» исключена пользователем. Для возврата предложен общий коэффициент углов: все ещё открытые когти достигают0 одновременно; это source-level план, не runtime controller. Совместимость промежуточных contacts/plane normal с P₀ и переходом thickness НЕ доказана одним общим коэффициентом. Нельзя в endpoint переключить normal на n₀ и объявить C0/speed continuity автоматически выполненной. Текущий uninstalled shader candidate/installed preview material на этом шаге не менялись.

## Отдельный transition HLSL candidate — исходник, без исполнения

Добавлен `tools/shaders/lapa5_lid_transition_candidate.hlsl`, **не скомпилирован/не установлен/не выполнен/не протестирован**. Текущие plane shader и saved preview material не изменялись. Указание «без тестов» сохранено; новых Unreal calls нет.

Контракт отделён от старого material: FrameNormal/FrameTangent (уже согласованный orthonormal frame), PlaneDistance, InnerRadius/OuterRadius и точный GeometryMode0/1/2. Mode0 — regular d<inner; mode1 — явный tapered opt-in inner<=d<outer; mode2 — commanded closed, plane не читается. Открытый frame должен происходить из трёх контактов; endpoint frame задаётся host отдельно. Это устраняет fixed+Z ограничение **в новом исходнике**, не в installed preview. Прямого consumer/dispatcher/material builder для этих inputs пока нет.

Наружная/внутренняя spherical surface сохраняют фактический rest radius вершины, aperture вычисляется по nominal radii для согласованных mesh rows. Near-radius1e-5 и frame1e-4 admission — численные guard candidates, НЕ доказательство точного контакта/orthogonality на GPU; остаточная неточность frame может исказить сферу. Host обязан подавать согласованные значения, не рассчитывать на эти допуски как скрытый repair. Поддерживается только существующая two-row rim topology; arbitrary радиальные подряды не поддерживаются.

В tapered inner aperture0, outer apertureacos(d/outer); стенка получается треугольным fan к inner pole. Для её регулярной части используется выведенная нормаль `(dh*e-dr*n)/hypot(dh,dr)`. На вершине конуса/closed rim нормаль в shader лишь конечный placeholder (в отличие от CPU reference None). Новый additional output GeometryValid1 говорит ТОЛЬКО об arithmetic admission; не означает regular normal/topology/contact/visibility. Локальный отказ по-прежнему возвращает rest WPO, НЕ closed-safe fallback; нельзя устанавливать без whole-pose host admission/recovery.

Closed endpoint схлопывает boundary вдоль переданного n; t1 задаётся точно−n. Не реализованы continuity/roll tracking host, траектории/коллизии когтей, атомарное обновление rig+material, shadow/topology/welding/min-thickness guarantees. Existing pose proposal preview_blockers пока относятся к СТАРОМУ installed material и остаются в силе. Shader source не заменяет разрешение на изменение вида стенки или production интеграцию.

## Source-only подготовка immutable pose proposal, также без тестов

Добавлен `tools/lapa5_attachment_pose_candidate.py`; **не импортирован/не выполнен/не протестирован**, без Unreal/shader/material/assets changes. Два явных entry points:

- `prepare_contact_pose`: откалиброванные3 points → прежний plane evaluator → shortest-arc frame; отказ при отрицательной closing side/antipodal cone/неразрешённом tapered mode. Нет radial projection/независимого d-controller. `allow_tapered=True` — opt-in разработки, не визуальная приёмка политики.
- `prepare_closed_pose`: отдельная явная CLOSED-команда с заданными center/normal/tangent и3 контактами уже у outer pole. Frame проверяется, не выводится из совпавших точек; несогласованные контакты отказывают без их перемещения. Нужны данные host о том, какой initial/previous frame допустим: данный модуль их не выдумывает/не хранит.

Результат — frozen proposal, **не вызов материала/рига и не разрешение pose publication**. `preview_blockers` явно отмечает неподдерживаемый installed material tapered режим и tilted closed (нынешний shader закрывается по fixed+Z). Пустые blockers НЕ являются доказательством production readiness: snapshot provenance/rig-mesh freshness/GPU contact/atomic application/коллизии/asset identity и вся кинематика не проверяются. Перед вызовом caller обязан обеспечить единый frame/snapshot для трёх точек; модуль не удостоверяет это.

Numerical1e-6 относительный допуск closed contacts — не сертификат точного mesh-стыка. При invalid open данных не происходит автоматического перехода в closed, и при ошибке closed inputs не публикуется частичный pose. Полностью закрытая команда остаётся обязательным визуальным состоянием; ошибки admission здесь не реализуют render fallback. Host recovery/render-safe policy по-прежнему отсутствует. Никаких дополнительных tests не подготовлено/не запущено по текущему указанию пользователя.

## Следующее source-only продолжение: нормаль стенки, без тестов

По явному указанию пользователя «продолжай без тестов» изменён только reference `tools/lapa5_closure_transition.py` и документация. Модуль не импортирован/не запущен, тесты не запускались/не менялись, Unreal/материал/ассеты не трогались. Это supersedes position-only/no-normal статус ниже только для нового исходника; нормали не проверены.

Для `delta_h=h_outer-h_inner`, `delta_r=rho_outer-rho_inner`, `rho(s)=(1-s)*rho_inner+s*rho_outer`:

`cross(dW/dphi,dW/ds) = rho(s)*(delta_h*e(phi)-delta_r*n)`.

В регулярной точке выбранная сторона нормали:

`N_wall = (delta_h*e(phi)-delta_r*n)/hypot(delta_h,delta_r)`.

Для плоского кольца delta_h0 это−n. Для tapered wall появляется радиальная составляющая, поэтому прежнюю−n на всю стенку переносить нельзя. При rho(s)0 или нулевой длине образующей reference возвращает **wall_normal=None**. В частности, в вершине конуса при s0 и на всём схлопнутом endpoint нет единственной regular wall normal. Это не invalid-команда и не повод открывать глаз; отсутствие нормали означает, что host/render topology должен отдельно обработать вырожденную поверхность. Окружающие outer/inner spherical faces сохраняют собственные radial normals.

Это аналитический кандидат, не измеренные normals mesh/GPU. Нет конечных разностей/численных сценариев/новых проверок, не доказаны освещение, shadow stability, скорость и сохранение контакта когтей. Предыдущие6 подготовленных transition-тестов нормали не покрывают и всё ещё не запускались. Shader preview по-прежнему использует старую regular−n и отдельный closed endpoint; этот source-only normal в материал не перенесён.

### Предлагаемый дальнейший host contract (ещё не реализован)

- В regular/tapered режимах единственный источник outer plane — три откалиброванные точки R27 в одном snapshot/frame, не независимый d-controller.
- В closed endpoint нужна явная команда и отдельно заданный/сохранённый frame. Invalid contacts без такой команды не приравнивать к закрытию; при отказе не назначать частично изменённый pose.
- При d26..27 нужен явный opt-in tapered policy, не молчаливый clamp. Текущий installed preview material этот диапазон не поддерживает; назначать reference результат туда нельзя.
- Рендер-политика для wall_normal=None должна учитывать zero-area faces; finite placeholder не становится геометрически правильной нормалью. Решение mesh topology/скрытия только вырожденных wall faces требует отдельной разработки и разрешения на изменение assets.
- Все3 claw contacts, shell parameters и режим должны публиковаться согласованно. GPU WPO не двигает bone landmarks автоматически. Закрытый fixed+Z preview не доказывает такую синхронизацию.

## Последующая source-only расчётная подготовка

Добавлены `tools/lapa5_closure_transition.py` и6 случаев `tools/test_lapa5_closure_transition.py`. **Не импортированы/не выполнены/не протестированы, не6/6**. Прежние closed-endpoint6/6 не покрывают новый transition. Shader/material не менялись; новых editor calls/tests нет. Продолжение трактуется как разработка кандидата, не художественная приёмка конуса/раннего заполнения проёма.

Reference получает уже выведенную host плоскость/явный orthonormal frame и выдаёт только inner/outer/wall positions. При d>=inner явный tapered mode, при d=outer endpoint с переданной normal, без plane-from-coincident-points. Проверки подготовлены для regular plane membership/radii, tapered endpoints, sampled C0 около inner tangent, collapse near/at outer, tilted+translated frame и invalid refusal. Нет host admission реальных контактов, скоростей/нормалей, GPU/всей mesh geometry/min-thickness/self-intersection/collision или реальных когтей. sqrt clamp внутри формулы только защищает arithmetic после диапазонной проверки, не допускает d>outer и не проецирует contacts.

Будущий exact запуск из tools: `python -m unittest -v test_lapa5_closure_transition` — отдельное явное разрешение, без full suite/повторов/Unreal. Никакого исполнения на этом шаге.

Source-only геометрическое предложение после static preview `bbbe52fb`. Не утверждённая политика толщины, не shader implementation. Никаких новых вычислительных запусков/tests/editor calls/asset edits. Текущий preview material остаётся без изменений.

## Почему одной регулярной плоскости недостаточно

Для concentric shell outer27/inner26 и oriented plane `dot(n,P-O)=d`:

- При `|d|<26` обе поверхности имеют круговое пересечение, стенка между окружностями плоская.
- При закрытии со стороны+n и `26<=d<27` наружная окружность ещё существует, внутренняя уже не существует как регулярная окружность.
- При `d=27` outer круг вырождается в полюс; три совпавших крепления больше не определяют n.

Сохранить одновременно обе сферические поверхности, плоскую стенку через обе и ненулевую наружную окружность при d>26 невозможно. Это не численная погрешность. Текущий material закономерно не реализует такой переход; простое переключение CommandedClosed не доказывает непрерывность.

## Предлагаемая, ещё не принятая смена формы стенки

Для closing-side диапазона `0<=d<=27` рассмотреть:

`alpha_outer = acos(d/27)`

`alpha_inner = acos(d/26)` при `d<26`, иначе **явный full-inner-sphere режим** `alpha_inner=0`.

Это не скрытое исправление off-sphere контактов и не clamp входной plane evaluator. Host сначала должен подтвердить допустимый режим/диапазон и согласованную наружную сферу. Три наружные attachment points по-прежнему задают n/d, outer circle не перемещается независимо от них. Ветка full-inner-sphere — предлагаемое изменение геометрии толщины, которое должно быть принято отдельно.

Пусть u/v — непрерывный ортонормальный frame плоскости, `e(phi)=cos(phi)u+sin(phi)v`:

`Q_outer(phi)=O+27*cos(alpha_outer)*n+27*sin(alpha_outer)*e(phi)`

`Q_inner(phi)=O+26*cos(alpha_inner)*n+26*sin(alpha_inner)*e(phi)`.

Стенка между соответствующими точками: `W(phi,s)=(1-s)*Q_inner(phi)+s*Q_outer(phi)`, `0<=s<=1`.

До d26 это обычное плоское кольцо. При d26 inner окружность схлопывается в `O+26*n`; дальше стенка становится **конической**, соединяя outer circle с inner pole. Она частично заполняет наружный проём, оставаясь внутри shell, — это видимое изменение формы стыка, не сохранение прежней плоской стенки. При d27 outer также схлопывается в `O+27*n`; обе сферические поверхности полные, стенка — вырожденный радиальный отрезок.

При подходе к d26 значения позиций совпадают с обеих сторон, но это только предложенная C0 позиционная непрерывность аналитической модели. Производная acos у касания неограничена: плавная скорость, нормали, topology и отсутствие самопересечений не доказаны. Ускорять/замедлять команду или скрыто менять реальные контакты под видом smoothing нельзя.

## Что это НЕ решает

- Такой переход не имеет постоянной минимальной толщины1см на всех треугольниках; требуется отдельная геометрическая/художественная оценка. Ранняя видимая закупорка проёма может не соответствовать желаемой анимации.
- Pole/rim zero-area triangles остаются; WPO не изменяет индексы и не сварит mesh. Приёмлемый render endpoint не сертификат manifold topology.
- Planar normal−n после d26 уже неверна. Нужны производные конической стенки/корректный выбор стороны и отдельная обработка вершины конуса. Нельзя оставить старую normal и объявить transition готовым.
- CPU plane evaluator сохраняет отказ на совпавших точках. Endpoint command должен явно закрывать shell, не интерпретировать invalid contacts как CLOSED.
- Для shader frame при самом endpoint нельзя вычислять n из coincident points. Вариант: host хранит последнюю принятую oriented normal/frame до входа в commanded closed; для старта сразу закрытым нужен явно согласованный initial frame. Сейчас shader closed использует fixed+Z, поэтому непрерывность tilted attack→closed НЕ реализована.
- Все три claw landmarks в endpoint должны согласованно приходить в выбранный outer pole. Конечные объёмные когти могут столкнуться; текущая R27 static translation proposal не является решением их траекторий/rotation/коллизий.
- Отрицательная closing side d≈−27 не покрывается этим предложением; orientation-side convention должна быть определена host, не угадана.

## Следующая развилка

Перед новым кодом принять или отклонить **коническую стенку после касания inner26**. Альтернатива требует иной конструкции cap/изменения внутренней поверхности/топологии, а не новой величины epsilon. Затем source-only общий host/shader contract, подготовка адресных математических проверок, отдельно разрешаемые запуск и preview. Старый scalar shader, текущий preview material и оригинальные assets не менять автоматически.
