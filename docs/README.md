# Техническая документация

[Игровая документация](../main.md)

| Вопрос | Документ |
|---|---|
| Где записать новое решение и как обозначить пробел? | [Правила документации](Documentation.md) |
| Как связать объекты, поведение и анимацию? | [Архитектура проекта](Architecture.md) |
| Какие задачи запланированы и что отложено? | [План разработки](Development.md) |
| Что означает предупреждение MOV на стенде? | [Временные ограничения движения](MovementFallbacks.md) |
| Что уже работает и в какой сборке? | [Состояние реализации](Implementation.md) |
| Как проверить требования? | [Критерии приёмки](Testing.md) · [Стенды движения](MovementChecks.md) |
| Как менялись прототипы? | [История изменений](History.md) |

## Поиск по подсистемам Бехолдера

| Подсистема | Требования | Технические материалы |
|---|---|---|
| Корпус, лапы, когти | [Свойства](../boss.md#свойства) | [Цепочка точек](BeholderPointChainLeg.md) · [Наведение Leg7](BeholderLeg7MotionAlgorithm.md) · [Крепление когтей](Lapa5RimIntegration.md) |
| Движение | [Физика и манёвры](../movmetnt.md) | [План и результаты](MovementPlan.md) · [Ходьба 4+4](BeholderDynamics.md#ходьба-44-в-quart) · [Скорость ходьбы на 206 м](BeholderDynamics.md#первые-206-м-в-quartf) · [Ступени на `T`](BeholderDynamics.md#ступени-на-t-в-cadencet) · [Поворот и прыжки на `J`](BeholderWaypoints.md#поворот-и-прыжки) · [Основной Play на `J`](BeholderDynamics.md#основной-play-streamshowa) · [Проверки показа](BeholderDynamics.md#проверка-streamshowa) · [Основной Play на `L`](BeholderDynamics.md#основной-play-streamturnf) · [Повороты, смена желания и задержки](BeholderDynamics.md#проверка-streamturnf) · [Обход и подвес](BeholderDynamics.md#проверка-streamstepc) · [Исполнитель UE 5.9](BeholderDynamics.md) · [Управление стендами](BeholderWaypoints.md#play-controls) |
| Прыжки | [Движение в прыжке](../movmetnt.md#8-качение-прыжки-и-движение-в-бою) | [Управление стендами 24–31](BeholderWaypoints.md#горизонтальные-прыжки) · [Основной Play](BeholderDynamics.md#основной-play-arcjumpc) · [Покадровый повтор](../to_work/arcJumpC/Replay.html) · [Четыре независимые кисти](BeholderDynamics.md#четыре-независимые-кисти) · [Диагональ 2 → 4](BeholderDynamics.md#диагональ-и-подготовка-захватов) · [Инерция и поворот на опорах](BeholderDynamics.md#инерция-и-поворот-на-опорах) · [Импульсы и скорость](../to_work/arcJumpC/Flight.svg) · [Приёмка и архив](BeholderDynamics.md#проверка-arcjumpc) · [Проверка полёта и посадки](MovementChecks.md#горизонтальные-прыжки) |
| Дальность прыжка | [Разгон и приём](../movmetnt.md#8-качение-прыжки-и-движение-в-бою) | [Управление стендами 32–42](BeholderWaypoints.md#дальность-прыжка) · [Основной Play](BeholderDynamics.md#основной-play-longjumpa) · [Стартовая стойка и разбег](BeholderDynamics.md#стартовая-стойка-и-разбег) · [Покадровый повтор](../to_work/longJumpA/Replay.html) · [Дальность и нагрузка](BeholderDynamics.md#дальность-и-нагрузка) · [Что ограничивает дальность](BeholderDynamics.md#что-ограничивает-дальность) · [Приёмка и архив](BeholderDynamics.md#независимая-проверка-longjumpa) |
| Глаза и бой | [Бой и восприятие](../boss_fight.md) | [Зрение и память DetectSys](DetectSys.md) · [Работа глаз](BeholderEyes.md) · [Ближний бой](BeholderWaypoints.md#melee-demo-ue-59) |
| Повреждения | [Нейтрализация и регенерация](../boss_fight.md#10-повреждения-нейтрализация-и-регенерация) | [Роли лап](BeholderLegOwnershipContract.md) · [Переходы при уроне](BeholderDamageTransitionPolicy.md) · [Числовая проверка](BeholderDamageNumericVerification.md) |

Отчёт об отдельной сборке фиксирует результат только в указанных условиях. Действующие игровые требования открываются из [основной концепции](../main.md).
