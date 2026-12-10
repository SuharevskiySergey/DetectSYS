# Сброс контролов после первого update: source-only разбор

Последующее source-only продолжение после controls1: `Lapa5IsolatedMeshTransferReview.md`. TransferOutputs anim-proxy storage не равно обновлению отображаемой mesh-позы; disabled mesh tick/editor update — кандидат stale pose, но mapping/rig bones ещё не измерены. Новых вызовов/refresh/solve не было.

## Последующая явно разрешённая проверка с ДВУМЯ update

Одна новая isolated assembly:4 component registration/owner readbacks,6 delegates unbound checks, preparatory update(0) с нулевыми контролами; затем установка Claw0..2=1 и readback ДО целевого update; второй update(0); readback ПОСЛЕ также1/1/1. Ровно2 explicit update, без повторов. Подтверждено удержание float controls этим порядком, не полная runtime-атрибуция предыдущего reset.

Кадр `Saved/Screenshots/Lapa5Isolated_f82e444a_open.png` (filename обозначает requested pose),1484×862/shadersCompiling0/non-realtime warning, просмотрен: треугольная геометрия по-прежнему заслоняет центр, зелёные фрагменты частично видимы. **Открытая mesh-поза визуально НЕ подтверждена**, несмотря на controls1. Нельзя считать float readback доказательством переноса transform через mapping/anim proxy/render. Bone transforms/mesh-render refresh в этом run отдельно не измерялись; причину расхождения не объявлять установленной.

Owned actor уничтожен/camera restored/session removed/9 protected saved hashes unchanged/8 source fields unchanged. Journal `Saved/Lapa5ThreePointPreview_f82e444ad05e44e78656bbef9036a27a.json`,explicit_update_calls2/controls_before_target_update1/after1,outcome two_updates_controls_retained_one. Solve22D428474C6D065128F6279B11A02DF0/cleanup3DD63CD44E7C883DF5076C824DAF9EE5. No save/compile/PIE/live-head changes. Следующий source-only шаг — путь mapping/render; новые исполнения отдельно разрешать.

После одного разрешённого isolated solve post-readback Claw0..2=0 вместо запрошенных1. Новый editor run/solve/tests не выполнялись; существующий CR/BP/mesh не менялись.

## Последовательность в UE5.6

- ControlRigComponent.cpp1346–1353: SetControlRigClass вызывает Initialize.
- Там же358–398: Initialize сбрасывает hierarchy pose и вызывает RequestInit, то есть не доказывает завершение всех будущих execution init/construction.
- SetControlFloat1049–1054 передаёт SetControlValue<float>; наша последовательность задавала текущие значения после назначения class/mapping, до первой update.
- Update486–550 вызывает SetupControlRigIfRequired, TransferInputs и Evaluate_AnyThread при bNeedsEvaluation. ResetPoseToInitial на509 ограничен Bone: **нельзя приписывать сброс float controls только этому bone-reset**.
- ControlRig.cpp887–896: первая execution при bRequiresInitExecution вызывает InitializeVM.
- Construction branch1184–1230 может ResetToDefault hierarchy и выполняет ResetPoseToInitial(All) перед construction event. Это механизм, способный сбросить current controls, заданные до первой execution.

Есть несколько initialization/construction путей; конкретный выполненный branch и значение каждого контроля непосредственно ДО update в предыдущем run не записаны. Поэтому это хорошо обоснованная гипотеза порядка инициализации, не окончательная runtime-атрибуция. Отсутствие bound игровых delegates в preview не исключает внутренних lifecycle reset движка.

## Следующая предлагаемая последовательность, не исполненная

1. Подтвердить завершение init/construction preview-рига поддерживаемым API, отдельно от целевого forward solve. Сначала изучить точный контракт этого API. Не выдавать дополнительный update за «бесплатный прогрев»: он может уже выполнять forward solve и потребует явного разрешения.
2. После этого установить Claw0..2=1 и прочитать их непосредственно перед solve. Если уже не1 — остановиться, не выполнять solve.
3. Один отдельно разрешённый forward solve, затем readback и сравнение целевых bone transforms/mesh mapping. Если controls не1 — не объявлять открытую позу успешной.
4. Только при успешном достижении цели — визуальный кадр; cleanup owned actor/camera/source fields/hash evidence.

Альтернатива с собственным preview-only pre-forward callback может вводить значения после reset, но меняет прежний контракт «делегаты не привязаны», требует отдельного аудита thread/reentrancy и разрешения. Пока callback не добавлять. Не менять initial values в общем rig asset, не править существующую голову и не повышать число update вслепую.
