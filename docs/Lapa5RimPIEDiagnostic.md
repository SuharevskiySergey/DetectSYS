# Одна PIE: две позы нового кольца — 2026-12-05

Пользователь ЯВНО разрешил через scope question один запуск собственной PIE:
30/60/90°, затем0/0/0°, readback креплений/материала и по одному снимку.
Это НЕ permission на повторные/дополнительные сценарии или полный suite.

## Численная проверка прошла для двух sampled поз

До запуска native PIEfalse/simfalse/shaders0. Найдены exact unique
BeholderLeg_Demo и child head в UEDPIE_0_Lvl_ThirdPerson. Каждая команда
SetHeadNailAngles вызвана ОДИН раз. После обычной интерполяции pause/eject
для static measurement/capture. Никаких дополнительных rig.update/Initialize,
ручных установок material/nail/pose variables, shader/material/BP edits.

Заранее заданные budgets: contact radius/plane residual1e−3 lid-local cm,
closed shared-pole error1e−3cm, command angle1e−4°. Head angles/rig controls
совпали с командами в обоих samples.

|Поза|Game sec после команды|Mode|d cm|Max radius error cm|Max plane error cm|Max P₀ error cm|
|---|---:|---:|---:|---:|---:|---:|
|30/60/90|7.668364644050598|0|12.404485702514648|1.5716214072369894e−6|1.7187032295140625e−6|не closed criterion|
|0/0/0|27.670353710651398|2|27|4.4761456763353635e−9|4.4761456763353635e−9|5.028297579382651e−9|

В обоих samples actual Eyelid material —
`MID_M_Lapa5_RimTransition_0`, parent
`/Game/BeholderPrototype/Materials/M_Lapa5_RimTransition.M_Lapa5_RimTransition`,
совпадает с head.RimMID. Runtime lazy replacement **сработал в этой PIE**;
это не постоянная правка существующего editor MID.

Для30/60/90 FrameNormal≈(0.560986817,0.0533266254,0.826105356),
FrameTangent≈(0.827282488,0,−0.561786175). Для closed exact n+Z/tangent+X.
OuterRadius27/InnerRadius26/center соответствуют установленному contract.

**Метод:** actual SkeletalMeshComponent bone WORLD transforms применены к
выбранным historical fully weighted fixture vertices (004index2/003index0/
005index3), затем обратным current Eyelid world transform в lid-local. Plane
residual сравнивает эти точки с ACTUAL MID n/d/center, а не только с ещё одним
выходом model evaluator. Это реальный bone-transfer readback, но НЕ fresh
skinned-vertex export/GPU-WPO readback/подтверждение skin weights или всего
основания. Старые unit suites/candidates не исполнялись.

## Снимки: визуальная приёмка НЕ достигнута

- `Saved/Screenshots/Lapa5Rim_5fa5ca63_30_60_90.png`.
- `Saved/Screenshots/Lapa5Rim_5fa5ca63_closed.png`.

Оба1484x862, shaders0, pie_ejected, сохранён non-realtime warning. Настройки
realtime/preferences не менялись. Камера в обоих случаях sphere-relative,
не reference orthographic; между captures игровые трансформы немного изменились.

На открытом снимке видны разошедшиеся когти и красная поверхность, но глаз и
кромка существенно перекрыты геометрией; нельзя объявить видимое раскрытие
соответствующим ТЗ. На закрытом снимке явной апертуры с этого ракурса не видно,
но центральная область также перекрыта; видны сегменты/полосы поверхности.
Это НЕ подтверждение полного покрытия со всех сторон, отсутствия пересечений,
GPU шва, качества normals/topology или художественная приёмка. Причина
затруднённого обзора не установлена: не приписывать её автоматически shader,
камере, конкретному компоненту или сбою pose transfer.

Mode1/tapered не был отдельно sampled: прохождение transition при закрытии
не равно его измерению. Не проверены все кадры/углы, запрещённые команды,
near-zero guards, столкновения, другие владельцы головы и повторный запуск.

## Завершение и сохранность

Собственная PIE остановлена; native PIEfalse/simfalse/editor world/shaders0
подтверждены. Камера восстановлена, независимый camera readback matches
(orientation modulo360). Session module удалён. Девять saved hashes не
изменились: headBP/legBP/rig/SKM/shell/new material/two old materials/map.
Тестовые значения/level/assets не сохранялись, новые assets не создавались.

Receipt:
`Saved/Lapa5RimPIE_20261205_5fa5ca6329004916b80515736e01f45e/Receipt.json`.
Command30/60/90 `3402AA914C1E8752008F4391A9B08205`, read
`12B9751B4DF3E4010110EABE0B29E28A`; commandclosed
`CCFE686E40FB51D78123A5B3CB12C5D3`, read
`9ED3F1CF4F0711EB64DFAEA509ACA82C`; cleanup
`125857484A74BA4CF3F67586959FFA18`.

Итог: numeric contact/plane/P₀ readback PASSED в двух точках времени,
**НЕ визуальная приёмка кольца**. Дополнительные проверки требуют нового scope.
