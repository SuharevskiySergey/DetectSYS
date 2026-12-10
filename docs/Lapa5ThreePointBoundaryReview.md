# Угловатость края: source-only диагностика перед изменением сетки

Последующее разрешённое визуальное A/B64/256 выполнено/очищено: `Lapa5DenseShellAB.md`. Крупная впадина сохраняется на256; одной плотности недостаточно. Новый comparison-only mesh сохранён, прежние ассеты не заменены. Missing smoothing groups/non-realtime caveats записаны; не окончательная атрибуция профилю/нормалям.

## Последующая отдельно разрешённая проверка

Один combined standalone run `python -m unittest -v test_lapa5_eyelid_aperture test_lapa5_eyelid_boundary_review` из tools **PASSED20/20**,0 failures/errors/exit0 (0.045s unittest). Затем ОДНА разрешённая численная выборка anchors(0.2,1,0.6),phase0,max1,radius27см,samples8/edge:

| Долготы | Samples | Sampled max, local cm | RMS, local cm |
| --- | --- | --- | --- |
|64|512|0.05241191158860541|0.022700451356912645|
|128|1024|0.013267069760155308|0.005702313750742358|
|256|2048|0.003382127688070313|0.001424670744506602|

Report с input/source hashes: `Saved/Lapa5ThreePointBoundary_4aff1197b6a14f92aff3403a31b279dd.json`. Никаких повторов/full suite/Unreal/новых preview/mesh generation/asset edits. Supersedes unrun8/diagnostic statuses ниже только для проверенной версии/выборки. Further execution needs new permission.

Для ЭТОГО профиля рост разрешения уменьшает sampled positional discrepancy примерно в4 раза за удвоение. На64 долготах sampled max≈0.524мм локально; в scale3 preview это≈1.572мм мирового масштаба, НЕ pixel error. Это аргумент, что плотная сетка точнее аппроксимирует формулу, но **не доказательство**, что заметная впадина/угловатость на снимке вызвана именно сеткой, а не профилем или shading. Не увеличивать установленный mesh вслепую. Настоящий максимум не ограничен сверху этими samples; GPU/импорт/сцена отдельно не измерялись.

После четырёх разрешённых preview-снимков у несимметричного края заметна угловатость. Причина **ещё не установлена**. Увеличивать разрешение mesh или менять installed shader без сравнения нельзя.

## Две разные причины

1. Сам математический профиль: piecewise cubic smoothstep с тремя anchors даёт C1, но не гарантирует C2 на anchors. Нулевая первая производная на каждой точке, большой контраст0.2→1 и полярная проекция сами могут давать заметный изгиб/впадину, сохраняющийся при более плотной сетке. Это не автоматически баг; художественная форма пока не согласована.
2. Дискретизация: существующий generator задаёт64 равномерные долготы. WPO меняет вершины, но край между ними остаётся прямолинейным. Это может добавлять фасетность сверх аналитического профиля. Нормали боковой стенки/их интерполяция, ракурс, перспектива и освещение — ещё отдельные источники видимого артефакта.

## Подготовленный evaluator

`tools/lapa5_eyelid_boundary_review.py` — чистая standalone source-only диагностика, **не импортирована/не выполнялась/не тестировалась**. На единичной сфере строит край A(phi), затем расстояния аналитических внутренних sample-точек до каждого прямого chord сегмента. Возвращает sampled max/RMS в локальных сантиметрах, worst azimuth, sample count и число collapsed points.

Предлагаемое сравнение64/128/256,8 interior samples на сегмент, radius27см, anchors(0.2,1,0.6),phase0. В уже снятом preview scale3: local error не равен world error и тем более screen pixels. Замер Python double не удостоверяет точные позиции вершин после UE import/HLSL float/GPU.

Возвращаемый максимум — **sampled нижняя оценка настоящего максимума**, не гарантированный upper bound. Нулевой positional discrepancy при(0,0,0) не делает collapsed rim правильной геометрией. Проверяется только edge, не full shell/rim triangles, normal shading, tangents, winding, eye/claw/body intersections или collision. Число долгот3..4096/subsamples1..64/list resolutions≤8 — технические бюджеты диагностики, не разрешение создать такие mesh assets.

## Предлагаемая интерпретация будущих результатов

- Если sampled chord error заметно падает при64→128→256, можно отдельно предложить более плотную новую mesh-копию для сравнения, не переделывая оригинал. Падение ошибки само по себе не означает, что угловатость на снимке вызвана только сеткой.
- Если аналитический контур сохраняет нежелательную впадину, увеличение mesh не меняет дизайн профиля. Тогда нужен отдельно согласованный вариант интерполяции/anchor targets, с равными anchors как regression invariant и без overshoot.
- Если граница гладкая, а shading остаётся ломаным — отдельно исследовать нормали/VertexInterpolator и реальную mesh топологию. Не выдавать edge-distance за normal validation.

## Следующий scoped шаг

Подготовлены8 source-only случаев `tools/test_lapa5_eyelid_boundary_review.py`: analytic circle sagitta, circle resolution, local radius scaling, collapsed count, asymmetric finite/bounded report, periodic phase, invalid inputs и resolution-list admission. **Не запущены/не8/8**; новый diagnostic также не импортирован/не исполнялся. Прежние aperture12/12 не покрывают эту диагностику/новые тесты.

Будущий targeted scope из tools: `python -m unittest -v test_lapa5_eyelid_boundary_review` (8 cases) либо отдельно разрешённый combined aperture+boundary20. Самостоятельная численная выборка64/128/256 остаётся отдельным диагностическим действием, не выполнена подготовкой исходников.

Подготовить unit cases для pure diagnostic (круглый профиль с аналитическим sagitta, scale proportionality, seam/closed/invalid budgets). Любое исполнение этих тестов/численной диагностической выборки требует отдельного разрешения; generic continue его не даёт. Ни Python diagnostic, ни новый preview/asset generation сейчас не запускались. Installed material/mesh/BP/rig не менялись.
