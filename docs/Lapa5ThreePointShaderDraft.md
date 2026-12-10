# Трёхточечное веко — неподключённый HLSL-кандидат

Последующий отдельно разрешённый статус: новый `M_Lapa5_EyelidThreePoint_Prototype` создан/скомпилирован/сохранён,13 узлов, compileErrors=[], referencers[]. См. `Lapa5ThreePointMaterialCompilation.md`/receipts. Он НЕ назначен mesh/BP/rig; старые ассеты/source hashes unchanged. Это supersedes draft uncompiled/uninstalled statements ниже только для сохранённого материала, не GPU numeric/visual validation. Был один deprecated Python API warning; source исправлен без повторного запуска builder. No PIE/runtime tests/motion; further work needs permission.

`tools/shaders/lapa5_lid_three_point.hlsl` добавлен отдельно от установленного `lapa5_lid.hlsl`. **Не компилировался, не исполнялся, материал/mesh/BP не создавались и не менялись.** Прежние12/12 относятся к Python double-модели, не к HLSL/GPU/материальной графовой связке.

## Предлагаемые входы Custom Expression

| Вход | Значение |
| --- | --- |
| LocalPosition | Rest/pre-skinned local position текущей отдельной оболочки |
| UV | Packed surfaces: U0..1 outer,2..3 inner,4..5 rim |
| AnchorOpening | float3 независимых ПОЛОЖЕНИЙ века, каждое0..1, не ClawPosition |
| MaxAperture | Угловой масштаб, finite clamp0.01..1.4; предложенный default1 |
| PhaseRadians | Азимут первого anchor; к контактам ЛАПА5 не откалиброван |

Выходы: основной float3 DeltaLocal и дополнительный float3 NormalLocal. Равные anchors должны математически воспроизводить scalar Opening; это ещё не измеренная float/GPU parity. World Position Offset должен получить преобразованный local delta, normal — преобразованную local normal, как в прежнем builder; нельзя напрямую подключать local delta к world output при трансформированном компоненте.

Сохранить два Custom nodes для vertex deformation и pixel normal. В прежней UE5.6 схеме pixel normal получает отдельный VertexInterpolator с rest-position: не подключать vertex-only PreSkinnedPosition непосредственно в pixel path. Оба узла должны получать одинаковые anchors/max/phase. TransformVector/нормализация и корректность при фактических component transforms/nonuniform scale требуют отдельной проверки, не предполагаются из формулы.

## Семантика и пределы

- Три120° сегмента с cubic smoothstep дают C1-профиль; угол/производная входят в нормаль боковой стенки. Outer/inner остаются сферическими поверхностями постоянного радиуса.
- Параметры здесь не интерполируются по времени. Host обязан отдельно сохранять плавные состояния века, не телепортировать позу новыми targets и не связывать anchors с текущим движением режущего когтя.
- При неfinite входах candidate возвращает zero WPO/конечный normal fallback. Это расхождение с Python ValueError, **не** gameplay fail-closed/закрытие глаза: остаётся rest mesh с маленьким отверстием. Проверка host inputs до установки параметров обязательна; логирование/отказ не реализованы shader-кодом.
- При A=0 rim коллапсирует. Fallback normal только стабилизирует число: валидная толщина/топология/occlusion/коллизия этим не доказаны. Угол atan2 в полюсах и пиксельная интерполяция ещё требуют просмотра.
- Shader fmod/float и Python modulo/double отличаются; очень большие фазы теряют точность, допустимый рабочий диапазон phase нужен до production interface. Не обещать симметрию вплоть до последнего float bit.
- WPO не обновляет collision; Nanite/bounds/shadow/mesh winding и пересечения с глазом/когтями/корпусом отдельно не проверены. Несимметричный spherical boundary не обязательно плоское кольцо — форма остаётся предложением.

## Следующее разрешаемое действие

Source-only подготовить сравнительные контрольные точки для будущего shader execution, включая equal anchors, asymmetric anchors, wrap/anchor neighborhoods и normal orientation. Python12/12 не распространять на новый shader. Любой компилятор/renderer/numeric diagnostic запуск требует отдельного разрешения.

Editor stage — только после согласования формы и отдельного scope: новый материал с новым именем, без перезаписи оригинала и без автоматического назначения в BP. Старый one-time `build_lapa5_lid_asset.py` не изменён и не переисполняется. Не создавался новый installer, не было Unreal calls/compile/save/PIE/motion. Не назначать параметры всем8 глазам и не использовать этот shader как разрешение на атаку/ходьбу.
