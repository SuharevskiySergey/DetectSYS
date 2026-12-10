# ЛАПА5: край века от трёх независимых точек — source-only предложение

Выбран независимый участок «Глаз и когти». Engine ownership/outer draft оставлен закрытым и не изменяется. Никаких вызовов Unreal, ассетов, рига, сборок, тестов, PIE или движения на этом этапе.

## Актуальная база, которую сохраняем

`BP_Lapa5_Head` использует настоящую копию ЛАПА5, орбиты когтей вокруг центра Sphere и GPU-деформируемую объёмную оболочку века. `docs/Lapa5Head.md` — актуальный статус; старый `BeholderPrototype.md` описывает сравнительный masked/конусный прототип. Не возвращать pivot к краю основания, не менять EyeTip/Roll/scale или оригинальную ЛАПА5.

Сейчас материал `tools/shaders/lapa5_lid.hlsl` получает один Opening и формирует круглое симметричное отверстие. Независимое удержание века уже существует; независимый ClawOverride — управление позой, НЕ законченный режущий удар с damage/contact/обязательным завершением. Не подключать новый профиль автоматически к когтю, иначе движущийся коготь потащит удерживаемое отверстие за собой.

## Следующий изолированный шаг

Добавлен **неподключённый математический кандидат** `tools/lapa5_eyelid_aperture.py`: три значения раскрытия века в азимутах phase,phase+120°,phase+240°. Между соседними значениями — кубический smoothstep, периодический по азимуту, с нулевой первой производной на anchors. Это bounded C1 профиль без перерегулирования между конечными значениями, не окончательная органическая поверхность.

При равных трёх значениях профиль математически возвращается к круглому отверстию прежнего scalar Opening. При разных — край лежит на сфере, но уже не обязан быть одной плоской окружностью: это **новое техническое предложение**, не утверждённая замена кольцевого края из ТЗ. Не объявлять такой режим принятой художественной формой до согласования/просмотра.

`phase` НЕ откалиброван по фактическим вершинам контакта/контролам Claw0..2. Отражённая FBX Y, радиальные плоскости и реальные точки контакта требуют отдельной сверки; 120° математической сетки не доказывают совпадение с текущими mesh contacts. MaxAperture0.01..1.4 и clamp controls0..1 соответствуют scalar shader; finite validation отдельно от shader behavior, NaN/Inf отказываются, не чинятся.

## Нормали и закрытие

Для поверхностей фиксированного радиуса нормали остаются ±radial. Для боковой стенки несимметричного края прежнего `-e_theta` недостаточно. При A(phi) кандидат normal пропорционален `A'(phi)*e_phi - sin(A)*e_theta`; evaluator возвращает нормированное направление. Закрытая точка A=0,A'=0 использует display fallback, но коллапс rim-треугольников остаётся вырожденной геометрией: это не доказательство толщины/отсутствия дыр, валидных коллизий или корректного освещения на полном закрытии.

Существующий mesh/shader/builder НЕ менялись. HLSL-порт/VertexInterpolator normals/материал и bounds WPO пока не реализованы и не проверены. Не вызывать установленный one-time builder повторно; он не является migration tool.

## Дальнейшая проверка (не разрешение запускать)

Сначала source-only unit cases: одинаковые controls, три anchors, wrap seam, отрицательные phi, bounded интерполяция/производные, derivative normal perpendicularity и nonfinite rejection. Численные тесты не заменяют сравнение рендера, вершинного winding, толщины, clipping, skin/claw/body пересечений и деформированной collision.

После отдельно разрешённой standalone проверки и согласования формы — предложить отдельный новый shader/material prototype без перезаписи текущих ассетов. Только по отдельному разрешению editor creation/compile/просмотр; установка в BP/PIE отдельно. Три anchor-положения века должны независимо удерживаться при движении когтя, а не получать его текущую позу как implicit target.

Боевой режущий ход, контакты/урон, опора/качение, native ownership и движение лап здесь не реализуются. Математический evaluator не выдаёт motion authorization.

## Статус

Последующая отдельно разрешённая combined aperture+boundary проверка **PASSED20/20**, затем одна numeric64/128/256 выборка выполнена; report/table в `Lapa5ThreePointBoundaryReview.md`. Новая диагностика численно проверена в этом scope, но GPU/визуальные причины угловатости не установлены. No Unreal/asset changes/full suite/retry; дальнейшее выполнение отдельно разрешать.

После отдельного разрешения выполнен и очищен статический preview одной оболочки/MID,4 screenshot poses; детали `Lapa5ThreePointVisualPreview.md`. Симметричное уменьшение/asymmetric contour/закрытие с одного ракурса наблюдаются, asymmetric край угловатый. Не вся голова, без глаза/когтей/PIE/анимации/collision/GPU numeric проверки. Actor удалён, камера возвращена,9 file hashes unchanged, no asset/level save. Не blanket permission на новые previews.

Новый материал по отдельно разрешённому create/compile/save scope **создан и compiled=true/errors[]/saved=true**,13 узлов; referencers[]. Receipt/details в `Lapa5ThreePointMaterialCompilation.md`. Не назначен; семь старых ассетов/два старых source hashes unchanged. Это не визуальная/GPU numeric проверка;12/12 остаётся только Python. Builder теперь installed create-only work, не переисполнять. Один deprecated warning, source-only guard API замена не запускалась повторно. Новых unit/runtime tests/PIE/motion не было.

После математических12/12 отдельно source-only добавлен `tools/shaders/lapa5_lid_three_point.hlsl` и `Lapa5ThreePointShaderDraft.md`. Неподключённый HLSL-порт профиля/derivative rim normal; НЕ скомпилирован/не исполнялся/не GPU-validated. Прежний shader/builder/ассеты/риг не менялись;12/12 не распространяется на HLSL. Неfinite shader fallback оставляет rest mesh, не безопасное закрытие; host validation и float-parity ещё отсутствуют. Нет нового editor installer/caller/назначения BP.

Последующая отдельно разрешённая проверка: один `python -m unittest -v test_lapa5_eyelid_aperture` из tools **PASSED12/12**,0 failures/errors, process exit0,0.005s по unittest. Без повторов/full suite/Unreal/editor/генерации ассетов. Покрывает перечисленные численные случаи evaluator/normal, supersedes unrun status ниже для проверенной версии. Не HLSL/GPU parity, реальная mesh/contact-phase калибровка, топология закрытия, коллизии или визуальная приёмка. Ассеты/шейдер/риг не менялись, production caller отсутствует. Дальнейшее выполнение требует нового разрешения.

Подготовлены12 standalone source cases в `tools/test_lapa5_eyelid_aperture.py`: symmetric equivalence, anchors/phase, periodicity, segment bounds/monotonicity, finite-difference derivative, C1 seam, clamps, invalid/nonfinite inputs, rim normal orthogonality/orientation, symmetric/closed fallback, extreme finite arithmetic и invalid normal samples. **Не запущены**, не12/12; production evaluator также не импортировался. Exact standalone command для будущего отдельно разрешённого запуска из tools: `python -m unittest -v test_lapa5_eyelid_aperture`. Никакой full suite/Unreal/editor/asset generation не запускались. Даже успех этих случаев не будет проверкой HLSL/геометрии/коллизий или художественной приёмкой.

Source-only implementation prepared, **не импортирован/не запущен/не проверен тестами**. Нет Unreal imports, файлового I/O или production caller. Само наличие формул/finite checks не означает численную или визуальную приёмку.
