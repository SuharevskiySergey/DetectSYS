# Перекрытие глаза: одна разрешённая visibility-проверка — 2026-12-05

## Последующий запрос «сохранить и показать»: PNG получен

Отдельно разрешена ONE PIE/ONE command30/60/90/ONE saved frame. Head angles
30/60/90 прочитаны после pause/eject. Labelled describe_view снова показал
глаз без central beige детали. Попытка удержать ответ в Code Mode globalThis
дала ReferenceError ПОСЛЕ успешного render/read; inline bytes не сохранены.
Затем один обычный screenshot БЕЗ camera movement в той же paused позе
сохранён: `Saved/Screenshots/Lapa5Head_30_60_90_saved_5146cb39.png`.
Итого один labelled read и один PNG capture, не один render call; дополнительных
PIE/команд/поз/visibility/material/asset changes не было.

PNG1484x862/shaders0/nonrealtime warning, глаз/iris/pupil и наклонённое кольцо
видны, прежняя central beige occlusion отсутствует. Внизу selection outline
сцены: его не скрывали изменением show flags. PNG показан browser.preview.
Это подтверждает чистый сохранённый кадр ПОСЛЕ describe_view; не окончательное
объяснение/устранение прошлой capture-проблемы и не геометрическая приёмка.

Своя PIE stopped/camera restored+readback/session removed/5saved hashes
unchanged; тестовые значения не сохранялись, settings/геометрия не менялись.
Receipt `Saved/Lapa5SavedFrame_5146cb39c5eb435e846f45d38c7dc455/Receipt.json`,
cleanup870960AF4A8B328840DFB496C5FF0881. Дальнейшие сценарии отдельно разрешать.

## Новейшее наблюдение: labelled frame без прежнего перекрытия

Пользователь отдельно разрешил ONE PIE/ONE30-60-90/pixel ownership+
labelled frame. CommandA033BE8744AD1BB571DAF7BE4D0EC640, angles exact
30/60/90 перед pause/eject. `inspect.describe_view` с labels=true и points
(.44,.43),(.55,.43),(.5,.54),(.5,.62),(.66,.33) определил **BP_Lapa5_Head9**
во всех5точках. Шесть actors в кадре, coverage головы9.75%.

**В возвращённом подписанном кадре глаз/iris/pupil и наклонённая круговая
апертура видны; прежняя central beige деталь отсутствует.** Frame показан
inline пользователю. Геометрия/visibility/material/collision не менялись.
Это опровергает необходимость немедленно удалять «вторую голову» по прежним
кадрам: самостоятельный duplicate actor не установлен. Нельзя приписать
hit-proxy ownership прежним пикселям, которых уже нет в новом frame.

До успешного describe_view два ответа VIEWPORT_NOT_READY (level tab under
another tab, fronted). Затем прямой describe_view без промежуточного editor
Python успешно прочитал кадр. Этот путь обновляет viewport/читает hit proxies;
он отличается от прежнего screenshot path. Сбой refresh/render-state или
порядка чтения — правдоподобное направление, но **не доказанная причина**:
нет контролируемого сравнения двух capture paths в одной paused позе.

Своя PIE stopped; camera restored/readback matches, session removed,
5saved hashes unchanged. Никаких новых asset fixes/compile/save/settings,
visibility operations/repeat PIE/extra poses. Только этот разрешённый sample;
ни полного визуального acceptance, ни устойчивого исправления capture bug
не объявлено. Receipt
`Saved/Lapa5PixelOwner_53547c786f5c4d0c93ceb50ddfbf8d08/Receipt.json`,
cleanup076B38D74F9D989E89DB289FDAD29DEA. Labelled PNG получен inline, отдельный
сохранённый image path инструментом не возвращён. Далее — история прошлых
снимков/гипотез, не текущий вывод о наличии duplicate.

## Последняя попытка editor/PIE overlap: BLOCKED, не исправлено

После запроса «исправляй» выполнен read-only inventory всех загруженных
MeshComponent через ObjectIterator в окрестности головы: отдельного второго
mesh owner не найден (64B5B32C467A93B545F339BA4FD0C2F9). Это не исключает
render proxy/геометрию с origin вне области. User edits BP_Lapa5_Head и
реконструкции child actors по changes_since замечены и НЕ откатывались.

Пользователь отдельно разрешил ONE PIE/30-60-90/TWO captures до/после
временного editor-only скрытия exact редакторской головы с restore. Попытка
остановлена ДО команды углов/скрытия/снимков: сохранённый editor child reference
инвалидировался при старте PIE (ObjectInstance null). Read-only recovery через
get_editor_world во время PIE вернул отказ editor-only lookup/None; никакой
подмены world игровым или guessed path не сделано. Повторной PIE не было.

Своя PIE остановлена, камера readback совпала,5saved hashes unchanged,
session removed. Commands0/visibility changes0/screenshots0. Нет новых
material/rig/BP/level edits/compile/save/preferences. Receipt
`Saved/Lapa5EditorOverlap_a45e2a609bf3470984ef7bde8c731de3/Receipt.json`,
cleanup1DA9A18D4F76A50364D0B0A7884A2A7A. Наложение не исправлено и
editor-world ghost не доказан; нужен безопасный способ читать editor world
при PIE без хранения инвалидируемого child reference и новый диагностический scope.

## Следующая отдельно разрешённая ONE PIE: вся голова / только меш лапы

Пользователь явно ответил «разреши и покажи» на scope: ONE PIE,
ONE command30/60/90, TWO fixed-camera captures: all4headmeshes hidden,
затем restorehead и только SKM_Tenticle hidden без propagation.
Эта отдельная сессия завершена; дальнейшие сценарии не разрешены автоматически.

Exact PIE BeholderLeg_Demo/HeadModule child/component worlds проверены.
Initial visibility5components true; после команды head angles30/60/90
подтверждены, затем pause/eject. Первый readback: HeadMesh/Eyelid/Iris/Pupil
false, SKM_Tenticletrue. Второй: четыре head components true,
SKM_Tenticlefalse. Между снимками игра paused, camera metadata совпадают.

- `Saved/Screenshots/Lapa5Owner_f6be9a22_head_hidden.png`: подвижные когти
  исчезли, но красная сферическая поверхность и central beige деталь остались.
- `Saved/Screenshots/Lapa5Owner_f6be9a22_leg_hidden.png`: три подвижных когтя
  видны; те же красная поверхность и central beige деталь также остались.

Следовательно, одиночное скрытие SKM_Tenticle и групповое скрытие четырёх
компонентов этой головы не устранили перекрытие. Это основание искать другой
primitive/owner/render-context, а НЕ удалять mesh головы или лапы наугад.
Точный оставшийся actor/primitive не определён; дубликат, editor-world ghost
или ошибка bridge остаются гипотезами, не установленной причиной.

Оба снимка1484x862/shaders0/pie_ejected/non-realtime warning; показаны через
browser.preview. Перед Stop восстановлены все5visibility/readback true,
angles30/60/90. Своя PIE stopped/native PIEfalse/simfalse, камера restored
с independent readback, session removed,7saved asset/map hashes unchanged.
Нет новых asset edits/settings/realtime/compile/level save/rig updates/extra
poses. Receipt `Saved/Lapa5OwnerIsolation_f6be9a2268b4478d8bcc5030223059f4/Receipt.json`.
Command4A7270D94F93C7874B732AA5068802D8, first visibility
2A69C4244C2E6B1709D197A8006F905A, second
E3BB12204645217EB9D1DDBD4964284B, restore620BDCBC47D10ACBE3F41298D6BC18F7,
cleanupBCBFA2D1487505FE4A42D4B33585D072.

Preflight сообщил о user edit Монстрик__по_требованию: changes_since прочитан,
actor location изменена пользователем. Её не восстанавливали/не трогали;
baseline hashes текущие, не откат прежних user changes.

## Последующее продолжение только чтением

Без новых PIE/tests/pose/visibility/capture/mutations прочитан exact editor leg:
execution522DEE7640C3876D1471BAB819B5093F.

- SKM_Tenticle действительно использует SKM_BeholderLeg_Prototype, world
  scale0.25, bones Hip/Knee01..08/Foot/Foot_end. Других bones головы нет;
  это не доказательство отсутствия произвольной геометрии, skinned к Foot.
- PerfectPointPos: bVisualizePointsInEditor=false, PointVisualizationScale1,
  VisualizationShapeCube; world location(-370,650,350). Не считать его
  подтверждённым владельцем central beige pyramid. Это EDITOR inventory,
  не прежнее состояние его PIE component.
- Native mesh inspect: одна секция/slot,11008triangles/5980vertices,
  reference bounds X0.315..1040.169, Y/Z приблизительно±19.493. Отдельной
  широкой головы в bounds/структуре не обнаружено, но semantic mesh parts
  и actual deformed PIE geometry этим не идентифицированы.
- Asset slot0 WorldGridMaterial; фактический component override M_Claw_Prototype
  уже подтверждён раньше. Не подменять component material asset-slot значением
  и не выполнять incidental material correction.

Исходник screenshot handler прочитан, но runtime capture world/primitive
identity не измерялись; метка pie_ejected сама по себе не является полным
доказательством принадлежности каждого видимого primitive. Нельзя объявить
сбой bridge или смешение миров установленной причиной по одному source review.

Следующее различающее наблюдение потребует отдельного разрешённого scope:
runtime inventory/render identification оставшейся поверхности либо временное
скрытие владельца лапы/обоих head components при сохранении камеры. Ни один
такой дополнительный сценарий в этом продолжении не запускался. Удаление
геометрии, скрытие кости Foot или постоянное скрытие лапы не обоснованы.

## Результат

Причина перекрытия ещё **не локализована до владельца/конкретной детали**.
Обычный вид после normal-only material fix всё ещё не показывает глаз.
Получены полезные различия трёх кадров с одной неподвижной камерой:

|Состояние|Наблюдение|
|---|---|
|HeadMesh/Eyelid visible|Три подвижных когтя; красная поверхность и крупная центральная бежевая деталь перекрывают область глаза|
|Только HeadMesh hidden|Три подвижных когтя исчезли; центральная бежевая деталь и красная поверхность остались|
|Только Eyelid hidden|Красная поверхность и центральная бежевая деталь всё ещё видны, три когтя остаются|

Центральную бежевую деталь нельзя продолжать автоматически считать одним из
трёх когтей HeadMesh: она пережила его скрытие. Скрытие Eyelid по отдельности
не устранило красное перекрытие. Это НЕ доказывает, что материал века исправен
по всей геометрии: возможны другие/дублирующие поверхности и неоднозначное
перекрытие. Владелец оставшегося occluder НЕ установлен; не приписывать его
автоматически лапе, CalibrationPointComponent, исходной ЛАПА5, другому actor
или render bridge. Оба компонента одновременно не скрывались — такого
четвёртого состояния в разрешённом сценарии не было.

## Разрешённый сценарий и исполнение

Пользователь через scope question ЯВНО разрешил ONE PIE, ONE command30/60/90°,
THREE fixed-camera captures normal/HeadMeshhidden/Eyelidhidden. Видимость
разрешена только в своей PIE-копии, затем restore/stop/camera restore. Не
разрешены новые позы, повторный запуск или дальнейшие hidden-component cases.

Initial native PIEfalse/simfalse/shaders0. Exact BeholderLeg_Demo и его
HeadModule child в UEDPIE_0_Lvl_ThirdPerson найдены, component owners проверены.
Initial visibility обе true. SetHeadNailAngles30/60/90 выполнен один раз.
Перед capture подтверждены exact head angles30/60/90 и новый MID с parent
M_Lapa5_RimTransition. Затем pause/eject; между тремя captures game оставался
paused, camera location/rotation совпадают в metadata снимков.

Visibility через `set_visibility(False,False)` без propagation. Во втором
состоянии actual visible flags HeadMeshfalse/Eyelidtrue; в третьем
HeadMeshtrue/Eyelidfalse; flags прочитаны после каждой смены. Никаких setters
материала, геометрии, нулевых углов или manual rig updates в сценарии не было.

Снимки1484x862/shaders0/pie_ejected, non-realtime warnings сохранены:

- `Saved/Screenshots/Lapa5Occlusion_bded6285_normal.png`;
- `Saved/Screenshots/Lapa5Occlusion_bded6285_no_headmesh.png`;
- `Saved/Screenshots/Lapa5Occlusion_bded6285_no_eyelid.png`.

Они относятся к версии с отдельным pixel-normal helper. Отсутствие прежних
заметных полос на части поверхности не считается контролируемым A/B proof:
прежняя сессия имела другую pose-time/world-camera, количественной оценки нет.
Визуальная приёмка раскрытия/стыка/полного закрытия НЕ достигнута.

## Restore и receipts

Перед Stop обе visibility восстановлены true, readback matches; head angles
остались30/60/90. Своя PIE stopped, затем native PIEfalse/simfalse/shaders0.
Original camera восстановлена, independent readback matches modulo360.
Session module удалён. Семь saved hashes unchanged: headBP/legBP/rig/SKM/shell/
new transition material/map. Не сохранялись level/assets/test values; настройки
realtime/preferences не менялись. Другие actors/components не скрывались.

Receipt:
`Saved/Lapa5Occlusion_20261205_bded62856db04456b6bbc1b3145dec7e/Receipt.json`.
Command01B17ACF48A4883009C9EF99B00D9E69, pose-read
D9F0B8954241EA3EB13465B6F7336EBF, hideHeadMesh
AEF92D1047DA50CC13F6829D0FCC8A0B, hideEyelid
46A35E67446B890AFC4545809A9129B2, visibility restore
C087CD8744A2AC82CC98809F1F5E231D, cleanup
2D9F6053467B970233AE6EBF433FCC7F.

## Последующее чтение — без нового диагностического запуска

Editor inventory: leg содержит SKM_Tenticle и PerfectPointPos
(CalibrationPointComponent), head — Eyelid/Iris/Pupil/HeadMesh. Наличие
CalibrationPointComponent не доказывает его участие в кадре.

Чтение actor roots в области editor вокруг лапы нашло BeholderLeg_Demo,
его head и BP_ObjectToSearch4; это НЕ исключает components с root за пределами
области или actors, существующие только в PIE. Read0A95C709478CDE54BE85B28BB92C7320.

Source engine CalibrationPointComponent умеет строить visualization pyramids,
но actual visualization flags/геометрия в PIE не измерены. В graph EventGraph/
Calculate_wish_To_Move/CheKToMOve не найден явный DrawDebug; Get_Perfect_Pos
содержит sphere traces, первый с явным DrawDebugTypeNone. Эти source reads не
устанавливают происхождение красной поверхности. Whole-BP code read отказал
RESULT_TOO_LARGE132002chars; повторные чтения ограничены graphName, мутаций нет.

Дальнейшее действие должно идентифицировать оставшуюся геометрию, не прятать
постоянно HeadMesh/Eyelid ради картинки. Дополнительный PIE/visibility case
требует нового разрешения; эта сессия завершена без повторов/полного suite.
