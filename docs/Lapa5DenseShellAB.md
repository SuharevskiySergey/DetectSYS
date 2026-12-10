# Статическое A/B оболочки64/256

Последующий source-only разбор формулы: `Lapa5ThreePointProfileReview.md`. C1 не гарантирует выпуклость, C2-замена сама по себе не решает форму; учитывать также видимость внутренней поверхности. Без новых запусков/изменений ассетов.

Отдельно разрешено создание/сохранение только новой `SM_Lapa5_EyelidShell_256Preview` и два статических снимка на одном временном акторе. Выполнено; старые ассеты не заменялись, головы/риг не менялись, уровень не сохранялся, PIE/движение не запускались.

Новая оболочка:256×24,13364 исходных вершин,24576 исходных треугольников. Import receipt: `Saved/Lapa5DenseShellImport_a0c2e59ce6db4547ac64543eb4997af6.json`. Builder `tools/build_lapa5_eyelid_256_preview.py` — уже исполненная create-only работа, не переимпортировать/перезаписывать автоматически.

## Условия и изображения

Один actor StaticMeshActor_1, scale3, один и тот же transient MID, AnchorOpening(0.2,1,0.6),phase0,max1. Камера(0,-90,4230),pitch−68.63/yaw90/roll0; оба PNG1484×862, shadersCompiling0.

-64: `Saved/Screenshots/Lapa5DenseAB_c6ab87bd_64.png`, SHA256 `D2837FB5B2E6AFF614705D2957B303B1776CEFB81091C8C5E24CE679190CD2FD`.
-256: `Saved/Screenshots/Lapa5DenseAB_c6ab87bd_256.png`, SHA256 `CDBD93AC9CC78374BE514AC4AB2A2D877977C28D8A32201717A87EAD28D7D9EF`.

Изображения просмотрены: мелкая фасетность на256 выглядит слабее, но крупная впадина слева сохраняется практически той же формы. Одно повышение плотности не устраняет наблюдаемую форму; не считать64 долготы единственной установленной причиной. Профиль/проекция/видимость внутренней поверхности и нормали требуют отдельного разбора, здесь не изолированы.

Оба capture предупредили viewport not realtime. Импорт новой оболочки предупредил отсутствие smoothing groups; одинаковое качество shading не удостоверено, несмотря на аналитические нормали материала. Один ракурс/одна поза/только оболочка: не художественная приёмка, GPU numeric parity, топология, collision, eye-claw intersections или animation acceptance.

## Завершение

Точный созданный actor уничтожен, камера восстановлена, module key удалён;10 защищённых file hashes совпали (9 прежних плюс новая оболочка). Никакой broad actor cleanup/forced GC/dirty flag reset/level save. Journal `Saved/Lapa5ThreePointPreview_c6ab87bd30e64295963d921bbd357828.json`: cleaned/destroyed_owned_actor/camera_restored/protected_files_unchanged. Evidence со снимками и switch/MID identity: `Saved/Lapa5DenseABEvidence_c6ab87bd.json`.

Новая оболочка остаётся сравнительным ассетом, не production-заменой. Дальнейшие previews/tests/asset edits требуют нового разрешения. Следующий разумный source-only шаг — разбор формы профиля и видимого внутреннего края, а не слепое увеличение сетки.
