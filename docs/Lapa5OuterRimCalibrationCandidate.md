# R27: явно согласованный source-only кандидат

Последующий один отдельно разрешённый численный вызов shared-pole API выполнен успешно/exit0, без тестов/Unreal/применения: `Lapa5SharedPoleCalculation.md` содержит P₀ и3 whole-claw delta в eyelid-local. Supersedes «никогда не выполнялся shared-pole API» ниже только для этого статического вызова; не сертифицирует калибровку/rig adapter/контакт/коллизии. Остальные orbit/transition/pose modules не запускались.

## Входные данные shared-P₀ candidate сохранены отдельно

`tools/fixtures/lapa5_shared_pole_candidate.json` — новый source-only snapshot входов, не installed calibration. Дословно перенесены current contact coordinates из read0E8BF5C245859C0759E33CB34FD67BDD и rotation-only eyelid axes из read3C7441F949D0831EB073CA85604AC7F9, с fixture hash/bone-control mapping. Эти2 reads **не один atomic snapshot**: manifest прямо отмечает false, не выдаёт provenance за подтверждённую синхронизацию.

Center/номинальные radii/кандидат n₀+Z/формула единой P₀ заданы явно. Target и whole-claw translations НЕ вычислялись, fixture не загружалась новым кодом/не проверялась новым запуском. Numerical axis tolerance null, runtime_authorizedfalse, artistic acceptancefalse. Файл не подключён к loader/rig/shader, не содержит уже разрешённой команды применения. Старые pose/axis candidates не переисполнялись; тесты/Unreal/ассеты не менялись. Следующий реальный переход к применению требует решения blockers, а не автоматического исполнения JSON.

Актуализация входных candidates read-only `0E8BF5C245859C0759E33CB34FD67BDD`: `Lapa5AttachmentLandmarkReview.md` содержит current mesh-transform→fixture contact координаты и Sphere center. Radii опять≈25, offsets у3 контактов разные; P₀/calibration delta solver НЕ запускался/не применялся, нет нового экспорта/fresh-pose proof. Bone origins не заменяют contacts. Tests/solve/asset changes отсутствуют.

Последующее source-only связывание: `prepare_closed_pose` теперь принимает `ClosedRimCalibrationProposal`, а не произвольные normal/center/outer_radius. Проверяет согласованность калибровки и три фактических контакта относительно её единой P₀; ничего не переносит/не публикует. Runtime identity калибровки/mesh snapshot provenance всё ещё отсутствуют. Подробности `Lapa5ClosureTransitionCandidate.md`; новых imports/execution/tests/Unreal/assets edits нет.

## Исправление closed калибровки: одна общая точка P₀

В системе навершия пользователь подтвердил единственную общую точку закрытия заданных дуг когтей0–90°. Открепление не требуется. Произвольный выбор нового closed direction для каждой атаки/наследование последнего наклона кольца больше НЕ является целевой политикой. Кольцо может наклоняться в открытых позах; endpoint определяется калибровкой кинематики модуля.

В `tools/lapa5_claw_rim_calibration.py` добавлен **не импортированный/не запущенный/не протестированный** `propose_closed_rim_calibration`. Для явно переданных center O, unit direction n₀ и radius R:

`P₀=O+R*n₀`, `q₀=q₁=q₂=P₀`, `delta_i=P₀-p_i_closed`.

Это отдельная явная перекалибровка: каждый коготь целиком переносится на собственный delta в нулевой позе. Plane evaluator не вызывается, совпадение не трактуется как invalid-open fallback. Нет автоматического выбора +Z, усреднения исторических контактов или трёх независимых radial directions. Направление n₀ — постоянная калибровка навершия, не новый игровой controller.

Сохранённый inventory `Saved/Lapa5AttachmentInventory_052e32c143d7431c84fba7bc371d6ec3.json` показывает origins трёх костей около(0,0,25) в eyelid-local при нулевых pose values. Это поддерживает кандидат n₀≈local+Z и P₀≈(0,0,27) для R27. Но origins НЕ attachment landmarks: существующие nearest fixture vertices имеют разный XY offset, их bone-local/skin/calibration acceptance всё ещё не подтверждены. В предыдущем объяснении «около0.64мм» — округлённая оценка максимального расхождения этих fixture contacts в eyelid-local units, не новый замер в Unreal или текущая world-scale дистанция. Точная P₀ не объявляется принятой по одному совпадению origins; авторство/поза snapshot прежние.

Прежний radial proposal ниже остаётся кандидатом ОТКРЫТОЙ статической позы. Он сохраняет разницу направлений контактов и сам по себе не гарантирует одну closed P₀; автоматически применять оба proposal к одному rig нельзя. Необходима единая rest/bone-local калибровка и spherical orbit retarget с проверкой zero/end pose. Head-local constant shifts не копировать в bone-local pins и не добавлять каждый кадр: это не сохранит сферическую дугу автоматически.

Новый API возвращает source points/radii/shared target/whole-claw deltas, никуда их не применяет. Он не удостоверяет closed-pose provenance, единственность реальных пересечений дуг, отсутствие столкновений когтей или стык всего основания. Предыдущие6/6 относятся к старой radial функции и НЕ покрывают новое добавление; тесты не менялись/не запускались по указанию пользователя «без тестов». Unreal/shader/material/rig/mesh/assets не менялись.

## Последующая отдельно разрешённая проверка

Один `python -m unittest -v test_lapa5_claw_rim_calibration` из tools **PASSED6/6**,0 failures/errors/exit0,0.001s unittest. Без повторов/full suite/Unreal. Supersedes unrun6/candidate статусы ниже для проверенной версии/набора. Подтверждены синтетические расчёты R27/rigid translations/plane-circle и отказы, НЕ реальная mesh-калибровка/видимый стык/коллизии/rig-shader integration/движение атаки/closed topology. Старые plane7 не перезапускались: не combined13/13. Candidate никуда не применён, ассеты/материал/риг не менялись. Дальнейшие исполнения требуют нового разрешения.

Подготовлены6 standalone случаев `tools/test_lapa5_claw_rim_calibration.py`: radii/originals, radial direction/shift, rigid pairwise distances, analytic plane-circle membership, translated frame/already calibrated, invalid/closed refusal. **Не запущены/не6/6**, новый candidate по-прежнему не импортирован/не выполнен. Старые plane7/7 не покрывают этот module/tests. Предлагаемый будущий exact command из tools: `python -m unittest -v test_lapa5_claw_rim_calibration`; отдельное разрешение, без full suite/combined автоматического scope. Тест rigid distances — синтетические вершины, не реальная mesh/skin/seam приёмка.

Пользователь выбрал «Подготовить вариант R27»: только расчёт/план, без Unreal/tests/asset edits. Реализация `tools/lapa5_claw_rim_calibration.py` **не импортирована/не запущена/не протестирована**; прежние7/7 plane tests её не покрывают.

## Геометрия предложения

Для трёх выбранных contact landmarks p_i в единой eyelid-local системе и центра сферы O:

`q_i = O + 27*(p_i-O)/length(p_i-O)`

`delta_i = q_i-p_i`.

Каждый коготь переносится ЦЕЛИКОМ на delta_i, без изменения rotation/scale. Это сохраняет форму/размер, но намеренно меняет его положение и прежнюю orbit-калибровку. Это **явная design-recalibration**, а не скрытая projection в plane evaluator: оригинальные p_i сохраняются в proposal, вместе с радиусами/новыми точками/сдвигами. Пока никакое применение не реализовано.

Далее только q_i определяют плоскость/окружность R27 через ранее проверенный circle_from_attachments. Центр/normal/aperture вычисляются по точкам. Никакой независимой коррекции кольца, чтобы скрыть рассогласование, не вводится. Для внутренней поверхности R26 при той же плоскости окружность другая; будущий shader должен учитывать thickness plane intersection, а не просто одинаковый polar angle для разных радиусов. Если плоскость не пересекает R26, inner rim topology требует отдельного решения — этот candidate её не реализует.

## Ограничения

- Nearest-center landmarks из fixture пока лишь кандидаты; их применение к выбранной открытой позе требует подтверждения реальных transforms и sphere center.
- Это статическое предложение, не новый controller/motion solver. Нельзя каждый кадр добавлять delta поверх прежнего сдвига: появится накопление. Нужна явная rest/bone-local calibration до последующего redesign движения.
- Перенос head-local delta в bone-local offset должен учитывать полную иерархию/scale, не копироваться напрямую как rig translation pin. Точный adapter не написан.
- Все три q_i должны быть различными/не коллинеарными, side_reference однозначным; иначе весь proposal отказывает. Closed-degenerate fallback не придуман.
- Нет collision/intersection/artistic/GPU/topology/постоянного attachment acceptance.

## Будущий изолированный scope, ещё не разрешённый

Сначала standalone tests для proposal: target radii, preserved radial directions, delta identity/rigid-distance invariance, circle membership, degeneracy/invalid/refusal. Запуск отдельно разрешать. Затем отдельный transient static-pose comparison до/после перекалибровки, только на копии отображаемых компонентов, с явным shader candidate, native ownership/registration/pose readbacks и cleanup. Изменение старого mesh/rig/material/BP, новые realtime/PIE/сохранения не следуют из согласия на source-only подготовку.
