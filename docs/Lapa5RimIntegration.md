# Интеграция кольца: установлено, runtime НЕ проверен — 2026-12-05

Последующее source/graph-only продолжение нашло vertex-radius admission,
ошибочно применённый к interpolated pixel positions. В normal Custom поставлен
отдельный pixel helper без этого vertex-only gate; native compiled/saved,
WPO Custom source hash и rig/BP/mesh/map hashes неизменны. **Новых tests/PIE
не было; перекрытие глаза не объявлено решённым.** `Lapa5RimNormalAudit.md`.

## Последующая отдельно разрешённая PIE: scoped numeric PASSED

После описанной ниже установки пользователь отдельно разрешил один запуск с
двумя позами30/60/90 и0/0/0. Новый MID реально установлен в PIE; actual mesh
bone→fixture contacts совпали с material plane/R27 в budgets1e−3cm; closed
P₀ error≤5.03e−9cm. **Визуальная приёмка НЕ достигнута:** глаз/кромка на
открытом кадре перекрыты геометрией; причины ещё не установлены. Mode1 и
полное покрытие со всех сторон не проверены. Своя PIE stopped/camera restored/
session removed/9saved hashes unchanged. `Lapa5RimPIEDiagnostic.md` содержит
точные результаты и ограничения. «Runtime не проверен» ниже superseded
ТОЛЬКО для двух sampled poses, не всей системы/всех кадров.

## Последующее продолжение: rig + два Blueprint подключены

Пользователь снова попросил продолжить интеграцию. Изменены и сохранены только
разрешённые prototype rig/headBP/legBP; новый материал создан на предыдущем этапе.
Финальные BP compilation/readback: UpToDate/0errors/0warnings; rig compiled/saved.
**Новые tests/PIE/diagnostic poses/explicit rig updates не запускались.** Старые
PIE receipts30/60/90 предшествуют этим изменениям и НЕ проверяют новую геометрию.

### Риг

В CR_Lapa5_Head изменены только3 `RotatedPivot{i}.Vector`. При прежнем
`PivotOffset{i}.A=p` новая ветка использует `p−δ`, то есть translation
`p−R*(p−δ)`. Это offset целой кости/когтя, а не проекция одной вершины и не
перенос pivot на край. Исходные mesh/skin/reference pose/axes не менялись.

δ получены из текущих INITIAL transforms рига и явных fixture indices
Circle_004=2, Circle_003=0, Circle_005=3. Использован полный inverse transform
initial bone, включая imported scale≈100, и mesh→lid ratio0.25, не просто
деление на scale. Общая P₀ — initial Sphere center в lid frame +27·localZ.
Текущие authoring coordinates центра:
`(-4.3430980768417857e−14,4.025412252245795e−6,8.940696829064093e−7)`.
Это отличается от прежнего current-pose snapshot на микровеличины; здесь
явно выбран INITIAL source frame, не объявлено сохранение прежней калибровки.
План и δ: `RigCalibrationPlan.json` рядом с backup. Все3 pin values прочитаны
после compile/save и совпали с записанными; это НЕ solve/skin readback.

### Лапа

- `CalculateHeadRimGeometry(Angle0..2)` —37nodes. Три модельные точки
  `RotateAngleAxis((0,0,27),Angle_i,current_initial_axis_i)` в sphere-centered
  lid frame задают плоскость. Нет независимого Opening для её n/d.
- All-zero имеет отдельный exact closed return: n+Z/tangent+X/d27/mode2.
  Одна открытая + две нулевых запрещена; range/NaN comparisons отказывают.
- Edges нормируются перед cross. Минимальные edge length1e−6cm и normalized
  cross length1e−6, division floors1e−6 — явные runtime guards, не коррекция
  входных точек. `d<=26.999998` защищает от float material value, округлённого
  в27 в НЕ-closed mode. Не прошедшая поза отказывается, а не превращается
  в closed и не подменяется clamp-проекцией. Поведение крайне малых углов и
  возможность задержки до exact endpoint не проверены.
- Mode0 для d<26, mode1 для26≤d<27, mode2 только exact commanded zero.
- `UpdateHeadControls` теперь57nodes: общий fraction
  `min(1,dt*(90/max(seconds,.01))/max(max_i|target_i−current_i|,1e−6))`
  для всех трёх углов. При fraction≥1 выбираются EXACT targets, иначе общий
  linear step. Независимые constant-speed nail interpolators удалены.
- Недопустимые TARGETS отказываются ещё до публикации. Общие Opening/demo
  пока сохраняют legacy target authority для когтей, но НЕ управляют кольцом.
  EyelidPosition/Override всё ещё обновляют legacy state, без material write.
- `PublishHeadRimPose`20nodes: inputs фиксируются на входе функции; geometry
  admission → ApplyRimMaterial → только при Appliedtrue все3 nails и compat
  positions. При отказе предыдущие углы/материал не публикуются частично.
  Это последовательная game-thread publication без latent nodes, НЕ доказанная
  render/mesh atomicity. HeadRig получает tick prerequisite на actor лапы;
  actual tick order/lifecycle не измерялись.

### Голова и материал

Head `OnPreForwardsSolve` остался пассивным clamp(degrees)/90→Claw0..2.
Добавлен `ApplyRimMaterial`16nodes: lazy создание MID с ЯВНЫМ source
M_Lapa5_RimTransition, хранение RimMID, параметры SphereCenterLocal/n/t/d/mode.
Создание MID не повторяется каждый Tick при валидном RimMID.

SCS Eyelid template теперь назначен M_Lapa5_RimTransition, native readback
подтверждён; instancesUpdated0. **У существующего editor head всё ещё старый
MID_M_EyeLid_Prototype_0**. Его не заменяли ручным игровым вызовом, чтобы не
исполнять runtime helper как скрытую проверку. Новый MID должен установиться
через обычный updater при запуске; фактическая работа этой ветки НЕ проверена.
Другие владельцы головы не перенесены на updater лапы.

15 точных старых nodes удалены из UpdateHeadControls, включая scalar Opening
material write и прежнюю независимую nail chain. Новые graph authoring plans
в `tools/lapa5_rim_*_graph_plan.json` уже применены: **не переисполнять**.

### Границы подтверждения и receipts

Финальный `IntegrationInstalled.json`, `GraphReadback.json` находятся в
`Saved/Lapa5RimIntegration_cf4c0d8ce3904a5aaeeaa00114fea5d1/`.
Final readback execution870A4855433B202E7BD6B18D06A87436. Head angles редактора
0/0/0, PIEfalse. Map и SKM saved hashes совпали с прежним mesh diagnostic
receipt; три старых материала совпали со свежими backups. HeadBP/legBP/rig
hashes изменились намеренно. Level не сохранялся, realtime/preferences/camera
не менялись; временные actors/sessions не создавались.

Landmarks — прежний fixture, не fresh skin export и не artistic acceptance.
Host пока предсказывает контакты по модели рига, НЕ читает actual mesh каждый
кадр. Engine TRS/nonuniform-scale rounding, mapping/initialization, положение
реальных оснований, шов дискретного shell64, near-closed admission, cone normals,
полное визуальное закрытие и collision остаются НЕ проверенными.

Authoring preparation дважды остановилась ДО rig plan/mutation: отсутствует
Python Quat.dot, затем отсутствовал временный файл для recovery. Исправленный
persisted prepare script выполнен1FA30B8B4ACAE52F9BE4B1B0FF74D7E7, после него
3 rig edits применены один раз. Initial graph batch отказал GRAPH_NOT_FOUND
до создания функции: top-level graph исправлен на EventGraph, затем97 edits
прошли. Это ошибки authoring setup, не диагностические тестовые позы.

Ниже — исторический промежуточный этап только материала; статусы «не подключён»
superseded только приведённым выше compile/readback, не runtime certification.

---

Пользователь разрешил изменения prototype rig/material/headBP/legBP с backups,
затем продолжение с tapered-переходом края к внутреннему полюсу. Тесты и PIE
не входят в этот этап. Это **не завершённое исправление кольца**.

## Выполнено

- Native preflight: PIEfalse/simfalse, текущий Lvl_ThirdPerson, shaders0.
- Свежие побайтовые копии текущих headBP, legBP, CR_Lapa5_Head и трёх
  материалов; SHA256 копий совпали с источниками. Каталог:
  `Saved/Lapa5RimIntegration_cf4c0d8ce3904a5aaeeaa00114fea5d1/`.
  Они сделаны ПОСЛЕ degree migration, не заменяют старые backups.
- Прочитаны `PivotOffset0..2.A` и `RotatedPivot0..2.Vector`:
  исходные pivot-векторы совпадают попарно, source links отсутствуют.
  Пины не изменялись; альтернативная algebraic correction ещё не установлена.
- Создан отдельный материал
  `/Game/BeholderPrototype/Materials/M_Lapa5_RimTransition`:18 nodes,
  native `compiled=true`, `compileErrors=[]`, `saved=true`.
- Материал использует `lapa5_lid_transition_candidate.hlsl` SHA256
  `63171caf6b1612e84f66cdfe3a6c753730de2de11cd83da614ab1171f8801ad5`.
  Параметры: SphereCenterLocal, FrameNormal, FrameTangent, PlaneDistance,
  InnerRadius26, OuterRadius27, GeometryMode0/1/2; Tint/Roughness.
  Closed defaults: mode2, normal+Z/tangent+X. Это значения нового материала,
  не новая authority для игрового closed endpoint.
- WPO и world normal подключены; отдельные custom outputs NormalLocal и
  GeometryValid. GeometryValid — арифметический output, не host admission.
- После компиляции все6 protected saved hashes совпали с baseline.
  Receipt `TransitionMaterial.json` в каталоге backup.

Creation execution `5CC3DBC64D4E45EE5DA11DBCC8903D52`, final receipt execution
`0961EF144DF7B1F8110BAC968E99603E`. Installer
`tools/build_lapa5_rim_transition_material.py` уже выполнен: **не переисполнять**.

## Что ещё НЕ сделано

Новый материал НЕ назначен голове. HeadBP/legBP/rig на этом этапе не изменены;
независимый старый Opening пока остаётся действующим поведением. Не установлены
R27 whole-claw correction, plane host, shared closing interpolation,
проверка допустимости всей позы и согласованная публикация pose/material.
Не исправлялся существующий masked MID override отдельной подменой.

Предыдущие проблемы lifecycle/mesh transfer не объявлены решёнными. Выбранные
fixture landmarks не стали свежим skin export вследствие компиляции материала.
Shader invalid zero-WPO fallback всё ещё rest aperture, а closed/collapsed faces
и normals требуют отдельной оценки. Скомпилированный материал не доказывает
визуальное полное закрытие, стык, topology, collision или artistic acceptance.

Следующая часть авторизованной интеграции — согласованная калибровка рига и
расчёт плоскости в лапе, затем подключение материала. Не подключать материал
отдельно к старому Opening. Тесты/PIE/новые диагностические позы не запускались.
