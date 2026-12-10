# Круговое веко: три разрешённые статические позы

По отдельному разрешению выполнен один preview существующих SM_Lapa5_EyelidShell/M_Lapa5_EyelidGeometry на временном transient actor StaticMeshActor_2, scale3, позиция(0,0,4000), без collision. Только новый component/MID, никаких назначений старым головам/ассетам. Helper: `tools/preview_lapa5_circular_material.py`, использует lifecycle прежнего preview, но НЕ вызывает трёхточечные pose/anchor параметры.

Один MID, MaxApertureRadians1, Opening1/0.5/0. Камера(0,-90,4230),pitch−68.63/yaw90/roll0; PNG1484×862, shadersCompiling0 на каждом capture:

- `Saved/Screenshots/Lapa5Circular_222b7bbe_open.png`
- `Saved/Screenshots/Lapa5Circular_222b7bbe_half.png`
- `Saved/Screenshots/Lapa5Circular_222b7bbe_closed.png`

Все три изображения просмотрены. Отверстие равномерно сужается, крупной asymmetric-впадины нет. В open видна освещённая внутренняя поверхность оболочки (глаз отсутствует). В closed просвета с этого ракурса не видно, но заметен слабый круговой след на поверхности; причина не изолирована. Не исправлять shader/mesh вслепую и не объявлять художественно готовым. Каждый capture предупредил viewport not realtime: это статические параметры, не animation/Tick проверка.

Cleanup выполнен: точный owned actor уничтожен, камера восстановлена, session key удалён,9 защищённых файлов совпали по SHA256 до/после. Никаких level/asset save, компиляции, PIE, движения, forced GC или принудительного сброса dirty flags. Journal `Saved/Lapa5ThreePointPreview_222b7bbe13ad470183db5870f783b9f0.json` имеет preview_kind=circular_scalar (исторический filename prefix сохранён lifecycle helper), stage=cleaned. Evidence с SHA трёх PNG: `Saved/Lapa5CircularEvidence_222b7bbe.json`.

Результат ограничен одной оболочкой/одним ракурсом/тремя статическими позами. Не проверены глаз/когти/тело и их пересечения, замкнутая топология, collision, GPU numeric parity, runtime head callback или все ракурсы/shadows. Дальнейшие исполнения/preview/asset edits требуют нового разрешения.
