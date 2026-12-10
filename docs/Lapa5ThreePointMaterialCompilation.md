# Трёхточечное веко — отдельный материал создан и скомпилирован

Последующий отдельно разрешённый статический preview выполнен и убран: `Lapa5ThreePointVisualPreview.md`. Четыре позы оболочки/open-half-asymmetric-closed видны на снимках, у asymmetric заметна угловатость; НЕ художественная/GPU numeric/collision приёмка. Временный actor удалён, камера восстановлена,9 protected file hashes unchanged; материал по-прежнему не назначен существующим головам/ассетам. Ни уровень, ни ассеты при preview не сохранялись.

## Разрешённый scope и результат

Пользователь отдельно выбрал «Создать и скомпилировать»: создать, скомпилировать и сохранить ТОЛЬКО `/Game/BeholderPrototype/Materials/M_Lapa5_EyelidThreePoint_Prototype`; при наличии destination остановиться без перезаписи. Ни mesh/Blueprint/rig/старый материал не менять и никуда материал не назначать. Без PIE, движения, runtime-тестов и автоматических повторов.

До создания asset query показал exists=false; Python дополнительно проверил registry/file/loaded-object absence. Один create-only запуск `tools/build_lapa5_three_point_material.py` создал13 узлов. Отдельный native `material.compile_material` ответил **compiled=true, compileErrors=[], saved=true**. Readback графа подтвердил13 узлов,18 соединений и пять параметров. Это shader compilation, **не** численная GPU-проверка/рендер/художественная приёмка.

Материал Surface/Opaque/twoSided=false, normals заданы как world-space (`tangent_space_normal=false` при создании). Два Custom nodes содержат одинаковый HLSL, каждый с5 inputs/одним additional NormalLocal output. Vertex branch читает PreSkinnedPosition; pixel normal branch получает rest position через отдельный VertexInterpolator. Local WPO/normal преобразуются Local→World, normal дополнительно Normalize. BaseColor/Tint и Roughness сохранены как отдельные параметры. По graph readback нет привязки к Time/ClawPosition/Blueprint.

Defaults: AnchorOpening=(1,1,1), MaxApertureRadians=1, PhaseRadians=0, Tint=(0.18,0.035,0.055), Roughness=0.65. Phase всё ещё не откалиброван к контактам ЛАПА5. Сам факт default1 не является проверкой открытой позы на меше.

Registry referencers после сохранения:[]; материал не назначался в рамках задачи. Исходные saved hashes семи защищённых ассетов (голова/BP лапы/CR/mesh/skeleton/оболочка/старый материал) и двух старых source-файлов совпали до создания/после создания/после compile. Это файловые hashes, не общий snapshot всех in-memory editor объектов. Сообщённые мостом сторонние изменения CR_OwnershipHead не трогались и не откатывались.

## Receipts

- Creation journal: `Saved/Lapa5ThreePointMaterialGraph_2300ea262cb942d98ada07f599415704.json`. Его compile-save-pending stage — историческая запись ДО native compile, не текущий результат.
- Closeout: `Saved/Lapa5ThreePointMaterialCompiled_2300ea262cb942d98ada07f599415704.json`.
- Closeout SHA256: `8A1951AD0B20305974DDE32DF368D48C5E8BDFADABA346152727E83769ED4929`.
- Saved .uasset SHA256: `F61AFF621A96DCF35ECA62F6A752ECA7900CE7FE239EBFBEE7701C53A98D0850`.
- Embedded shader source SHA256: `809412af75e917358be63e381becd4614bbd6184aea001e0f15dcee50d0e18f0`.
- Creation executionId: `0DB44C1A4B1D553CCB2853997DAE652D`, MCP codeSha256 `6d38cd3608d8cb20db3e56582cbaef201991d24069b9432b181de8ea536cc2ff` (tool execution hash, not a claim about every imported file).

Creation emitted ONE deprecated `EditorLevelLibrary.get_game_world` Python warning. Builder source was switched afterward to UnrealEditorSubsystem, **not rerun/tested**. Native compile reported no errors; do not describe the entire operation as warning-free. No automatic rerun/recompile was used.

## Non-idempotent installed work

`tools/build_lapa5_three_point_material.py` is now a completed create-only graph plan, NOT a pending installer. It refuses this existing destination and must not be reapplied or changed to overwrite it. No mesh assignment, bounds extension or BP changes occur in this builder. Source comments saying uninstalled/not-compiled in embedded HLSL describe the earlier draft; this receipt supersedes those comments for the compiled material only, not runtime/GPU numerical validation.

Further material edits/parameter scenarios/preview rendering, assignment to a NEW isolated preview, saving a level, PIE or visual tests require separately agreed scope. Shader finite fallback remains rest mesh rather than certified closure. Closed topology, rim shading, nonuniform scale, WPO bounds/shadows, tissue/claw/eye/body intersections and collision remain unverified. Existing Python12/12 still covers only the standalone math model; no new unit/runtime tests ran here.
