# Один переход закрытия — ограниченная выборка, 2026-12-05

## Следующая отдельно разрешённая замедленная проверка:18samples/11intermediate

После предыдущей редкой выборки пользователь ЯВНО разрешил ONE новую PIE:
30/60/90→0/0/0, временно ClawTransitionSeconds4s ТОЛЬКО игровой копии,
restore original duration перед Stop. Это не повтор на прежней скорости и
не permission на дополнительные позы/запуски.

Новый `tools/diagnose_lapa5_rim_slow_closing_once.py` выполнен один раз;
из прежнего helper переиспользована только read-only sample(s), не старые
begin/commands/callback. Две команды total, runtime duration4 прочитана после
установки. Callback6game seconds/1000cap, автоматически removed при completion.

- **18samples,11intermediate**, среди intermediate есть mode0 и mode1;
  **2tapered samples**. Остальные после закрытия, finalmode2.
- Max interval между intermediate samples≈0.3333334923game seconds.
- Max plane residual **2.7098454271623496e−6 lid-local cm**;
  max radius residual **1.3939487679692775e−6cm**.
- Final angles exact0/0/0, max P₀ error **5.028375801264918e−9cm**.
- Reads angles-before/after stable, max shared-fraction spread
  **3.1789143872806847e−8**.
- **Sampled contacts PASSED** прежние explicit budgets1e−3cm/1e−4°.

Это более плотная проверка выбранных attachment points на ЗАМЕДЛЕННОМ ходе,
не доказательство continuous collision-free/allframes/GPU/всего основания.
Не переносить результат автоматически на исходную скорость0.4s или другие
углы. Sample interval показывает реальную дискретность; невидимые engine
substeps и реальные skinned/WPO vertices не измерялись.

Original ClawTransitionSeconds восстановлено в PIE и readback совпал до Stop.
Callback removed, ownPIEstopped, session+driverremoved,6saved hashes unchanged.
Ни screenshot/camera/preferences/visibility/rig/material edits, ни level/asset
save не было. Скрипт уже исполнен, не переисполнять автоматически.
Receipt `Saved/Lapa5SlowClosing_03c7510dd02b4d53a5306614b1bb7a94/Receipt.json`;
openCAB5493B40A930360BAC4186B1961F64, close+arm
D7AC8A3843881CCE0C54E9BC5CEDC33E, summary+restore
CB94538E49607544ADC0C6A479A4EA89, cleanupFE1624C54B396A9B69108D8CC23EB0A7.

Ниже сохранена предыдущая проверка на исходной скорости, не объединённая
с этой в один полный suite.

Пользователь явно разрешил ONE PIE/ONE transition30/60/90→0/0/0 с записью
контактов/материала во время движения. Всего две команды: открыть в30/60/90,
после достижения initial pose закрыть0/0/0. Без новых поз/повторов/asset edits.

## Исполнение

`tools/diagnose_lapa5_rim_closing_once.py` уже выполнен — не переисполнять без
нового разрешения. Собственная PIE при initial PIEfalse. Exact leg/head мира
UEDPIE_0_Lvl_ThirdPerson проверены. Контакты — actual mesh bone getters,
применённые к прежним fully weighted fixture indices2/0/3, переведённые в
current Eyelid local. Material parent M_Lapa5_RimTransition проверяется.

Один временный Slate post-tick callback собирал sample на каждое новое
game time, без additional rig updates. Window2game seconds, cap600samples;
callback сам отключился. Сохранялись head angles before/after read, material
n/d/mode и3точки/radius/plane/P₀ errors. Это sampled getters, не atomic
mesh/render snapshot и не доказательство hidden engine substeps.

## Результат

- Всего **6samples**, среди них **ТОЛЬКО1 intermediate sample**, он mode1
  (tapered). Остальные — closedmode2. Открытая начальная поза прочитана
  отдельно до close command. Mode0 во время движения не sampled.
- Max plane error в6samples **1.4307222286902288e−6 lid-local cm**.
- Max radius error **1.356625070059181e−7cm**.
- Final angles exact0/0/0, mode2, max shared-P₀ error
  **5.02832108563865e−9cm**.
- Все reads angles-before/after stable. Max spread angle_i/(30,60,90)_i=0
  в сохранённых samples; общий fraction согласован в этих точках времени.
- Budgets заданы до запуска: radius/plane/P₀1e−3cm, angles1e−4°.
  **Sampled contacts PASSED**, callback errors нет.

**Это НЕ достаточное покрытие всего перехода:** одна промежуточная точка
не доказывает отсутствие отрыва между frames, в unsampled mode0 и near-zero
window. Причина редкой выборки/фактический game tick rate не устанавливались;
не выдавать6samples за6intermediate frames или непрерывный прогон.
Нет freshskin/GPU rim/всей поверхности основания/collision/визуальной приёмки.
Дополнительная медленная траектория/частота/другой callback не применялись
автоматически и потребуют нового scope, не скрытого изменения скорости.

## Завершение

Callback удалён до Stop; своя PIE stopped; session+driver modules removed.
6saved hashes unchanged (headBP/legBP/rig/SKM/material/map). Камера, настройки,
материалы/visibility/rig graph не менялись. Снимков нет, test values/assets/
level не сохранялись. Python source и этот документ — диагностические
артефакты, не изменение production motion.

Receipt `Saved/Lapa5RimClosing_00daf55119f34e8280e1a8e01bc0fa8e/Receipt.json`.
Open94C99AB34E8C3400369CCA88FAC636C5, close+arm
B0CCD3AE4592189F26D6D993AB4A25A5, summary98171A454E36C2F283B4B18ECE6A8C1F,
cleanup0EC1D02E4877DA9C935D93BD1F83CA65.
