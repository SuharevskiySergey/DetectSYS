# Трёхточечное веко — ограниченный статический preview

Последующее отдельно разрешённое A/B64/256 завершено: `Lapa5DenseShellAB.md`. Мелкая фасетность слабее, крупная левая впадина сохраняется. Создан только новый comparison mesh; actor удалён/camera restored/10 protected hashes unchanged/no level save. Не production-замена и не shading/artistic acceptance.

## Scope

Пользователь отдельно разрешил preview и снимки: один временный актор оболочки с существующим mesh, transient dynamic material instance нового материала, симметричные/несимметричные позы; затем удаление ТОЛЬКО созданного актора. Без назначения в существующие головы, asset/level save, PIE, анимации, движения лап или изменений rig/mesh/material assets.

Выполнено через `tools/preview_lapa5_three_point_material.py`: transient StaticMeshActor с меткой `Lapa5ThreePointPreview_10f6dc11e3fc4bcba468acfcca2491a4`, позиция(0,0,4000), scale3. Collision выключена, bounds_scale2 задан ТОЛЬКО новому component. Parent material/mesh assets не менялись. Floating placement намеренное, tag mcp.placement.ok. Глаз/когти не добавлялись: это просмотр одной оболочки, не всей головы.

## Четыре снимка одного ракурса

Камера(0,-180,4460), rotation pitch−68.63/yaw90/roll0. Все PNG1484×862, shadersCompiling=0. PhaseRadians0/MaxApertureRadians1, изменялись только параметры MID.

| Поза | AnchorOpening | Снимок |
| --- | --- | --- |
| open | (1,1,1) | `Saved/Screenshots/Lapa5ThreePoint_10f6dc11_open.png` |
| half | (0.5,0.5,0.5) | `Saved/Screenshots/Lapa5ThreePoint_10f6dc11_half.png` |
| asymmetric | (0.2,1,0.6) | `Saved/Screenshots/Lapa5ThreePoint_10f6dc11_asymmetric.png` |
| closed | (0,0,0) | `Saved/Screenshots/Lapa5ThreePoint_10f6dc11_closed.png` |

Просмотрены сами изображения: симметричное отверстие заметно сужается; неравные anchors дают несимметричный контур с видимой угловатостью/фасетностью; в закрытой позе с ЭТОГО ракурса отверстия не видно. В открытой оболочке видны внутренняя поверхность и край, без собственного глазного яблока. Это не оценка видимости глаза или сохранения обзора при движении когтя.

Каждый capture сообщил viewport not realtime. Realtime намеренно не включался: здесь статические material-параметры/снимки, без Tick/анимации; предупреждение записано, не выдавать за warning-free animated test. No automatic retries.

## Cleanup / сохранность

Удалён точный actor reference, созданный этим session module; destroy_actor вернул true. Не выполнялись поиск/массовое удаление или rollback чужих объектов. Камера возвращена к исходным координатам/повороту. Session module удалён из sys.modules, MID reference освобождён; forced GC не вызывался.

Hashes9 защищённых файлов (новый материал, прежняя оболочка/материал, BP головы/лапы, CR/mesh/skeleton головы и Lvl_ThirdPerson.umap) совпали до/после. Уровень не сохранялся, ассеты не сохранялись/не переназначались; это не обещание отсутствия editor dirty/undo/log churn после spawn/delete. Dirty-флаги принудительно не очищались, пользовательские изменения не откатывались.

Journal: `Saved/Lapa5ThreePointPreview_10f6dc11e3fc4bcba468acfcca2491a4.json`, stage cleaned/destroyed_owned_actor=true/camera_restored=true/protected_files_unchanged=true. Closeout с SHA снимков: `Saved/Lapa5ThreePointPreviewEvidence_10f6dc11e3fc4bcba468acfcca2491a4.json`, SHA256 `93897E5B56A4839E396C103EA26E563A381D0FF9DB52908E426475B102C36A22`.

## Вывод и следующий шаг

Позднейший отдельно разрешённый offline comparison после20/20: sampled max local chord errors64→128→256 =0.052412/0.013267/0.003382см. `Lapa5ThreePointBoundaryReview.md`/Saved receipt содержат детали. Это не pixel/shading measurement и не однозначная атрибуция угловатости на снимке; preview не повторялся, mesh/material не менялись.

Source-only продолжение: `Lapa5ThreePointBoundaryReview.md`/`tools/lapa5_eyelid_boundary_review.py` готовят sampled chord-distance сравнение64/128/256 долгот. НЕ запущено/не проверено; источник видимой угловатости пока не установлен. Текущие mesh/shader/assets не менялись; новые просмотры/диагностика отдельно разрешать.

Подтверждена ограниченная визуальная реакция shader на четыре набора параметров, **не** художественная приёмка. Нельзя объявлять GPU-численную parity с Python, проверку всех ракурсов/топологии, отсутствие seam/normal artifacts, тканевых/когтевых пересечений, collision, WPO bounds/shadows во всех условиях или поддержку nonuniform scale.

Ближайшая source-only задача — локализовать угловатость края (mesh discretization против формы профиля/normal interpolation) без изменения установленных ассетов. Не увеличивать mesh resolution и не переназначать материал вслепую: сначала отдельно предложить изолированный сравнительный scope. Фаза контактов Claw0..2 и художественная несимметричная форма пока не приняты. Новые editor previews/tests/PIE/asset edits требуют разрешения; выполненный preview не является blanket grant.
