# Аудит материала и отдельная поправка normals — 2026-12-05

Последующая отдельно разрешённая ONE PIE/three captures после поправки:
normal/HeadMeshhidden/Eyelidhidden при30/60/90. Перекрытие осталось; central
beige деталь переживает HeadMeshhidden, красная поверхность переживает
Eyelidhidden. Exact owner ещё неизвестен, визуального исправления не доказано.
`Lapa5OcclusionDiagnostic.md`; PIE/visibility/camera восстановлены,7hashes
unchanged. Это не геометрическая/normal all-mode приёмка и не новый grant.

Продолжение после двух разрешённых PIE samples выполнено БЕЗ новых тестов,
PIE, diagnostic poses, snapshots или game-function calls. Пользовательское
разрешение на prototype material integration/compilation сохраняется; generic
«продолжай» не использовалось как разрешение новой проверки.

## Найденный дефект пиксельной ветки

Обе Custom nodes M_Lapa5_RimTransition содержали один и тот же vertex-oriented
source. У vertex Custom вход LocalPosition — rest vertex на номинальном радиусе.
У normal Custom тот же вход идёт через VertexInterpolator: внутри треугольника
это barycentric interpolation его трёх вершин, а не point на сфере.

Для разных вершин сферы convex combination лежит внутри сферы. Поэтому
условие `abs(length(LocalPosition)/nominalRadius−1)<=1e−5` нельзя применять
как admission к пикселю. Оно может отвергать корректные interior fragments
и возвращать начальную NormalLocal=(0,0,1). Это дефект source-level contract,
а НЕ измеренная доля пикселей/причина всех полос в прежнем screenshot.

До изменения native graph connections прочитаны:

- Custom_0 output0 → Transform_0 → WorldPositionOffset;
- Custom_1 output1 NormalLocal → Transform_1 → Normalize → Normal.

## Выполненная поправка

Свежая копия material asset и прежнего vertex HLSL, hashes подтверждены:
`Saved/Lapa5RimNormalFix_20261205_0664e33583d94225be66115b9039fcd6/`.

Добавлен отдельный `tools/shaders/lapa5_lid_transition_normal.hlsl` и установлен
ТОЛЬКО в MaterialExpressionCustom_1. Inputs8/outputs2, nodes18 и connections
не менялись. Pixel helper сохраняет frame/finite/mode/range checks, считает
аналитическую normal по interpolated rest direction и packed surface class,
но НЕ требует равенства interpolated radius номинальному. Wall normal в
regular/tapered режимах считается отдельно; closed rim/apex normal остаётся
конечным placeholder, а не сертификатом невырожденной геометрии.

Primary output helper всегда0 и не должен подключаться к WPO. GeometryValid
в pixel helper всегда0: этот source вообще НЕ допускает геометрию/контакты.
Normal остаётся аналитическим приближением, не точной normal деформированного
треугольника. Произвольный nonuniform-scale inverse-transpose не добавлялся.

Материал native compiledtrue/compileErrors[]/savedtrue. Исходник Custom_0
побайтово прежний SHA256
`63171caf6b1612e84f66cdfe3a6c753730de2de11cd83da614ab1171f8801ad5`.
Новый pixel source SHA256
`b020921cf65cff3c9e9dc9ba129da4e17a17a0a34dd020ee2711961f9e57d078`.
Rig/headBP/legBP/SKM/shell/map/vertex shader saved hashes не изменились.
Только новый transition material сохранён заново.

Installer `tools/fix_lapa5_rim_pixel_normal.py` **УЖЕ ПРИМЕНЁН, не повторять**.
Execution319340B34414A1607D5E3DB023D6F659, final source/hash readback
CEE158754C0A0C8D7241F98B5595ED2C. Receipt.json в каталоге backup.

## Что ещё установлено чтением, но не является причиной перекрытия

- Current editor inventory0A9146EB4D45AD670F10D692A30BE9BB: Iris/Pupil visible,
  hidden_in_gamefalse, attached to EyeRoot; relativeZ24/25.5, прежние assets и
  materials. HeadMesh scale0.25, Eyelid relative identity. Это не PIE inventory
  и не проверка отсутствия foreground occluder во время прежних captures.
- Packed UV source generator и shader согласованы: U0..1 outer,2..3 inner,
  4..5 rim. Не обнаружено source противоречия по этим меткам; live GPU UV не
  экспортировали и mesh не переимпортировали.
- Не подтверждено предположение «TransformVector игнорирует scale»:
  UE5.6 HLSLMaterialTranslator.cpp11299–11305/11635–11637 ведёт Local→World
  vector через TransformLocalVectorToWorld. MaterialTemplate.ush801–806,
  1675–1688 использует LocalToWorld3x3 (для instancing отдельный путь).
  Это source audit, не сравнение с загруженным shader bytecode.

**Причина отсутствия видимого глаза/кромки всё ещё не установлена.** Поправка
normal source не объявляется исправлением этой проблемы и не двигает/скрывает
геометрию ради снимка. Геометрия WPO, плоскость, углы и калибровка не изменялись.
Визуальный эффект новой pixel ветки ещё не проверен; прежние PIE screenshots
относятся к material версии ДО этой поправки. Следующий визуальный/PIE сценарий
нуждается в отдельном разрешении.
