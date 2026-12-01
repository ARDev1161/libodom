# M11 — диагностика противоречащих источников и целостность оценки

2026-12-01. Исследовательский обзор, не новый обязательный алгоритм и не критерий M11 PASS. Приоритет — закончить базовую четырёхплатформенную матрицу, затем сравнивать кандидаты на независимых записях. Не менять production fusion до результатов и приёмки. См. [probabilistic fusion](probabilistic_fusion.md), [track fusion review](track_fusion_review.md), [M11 protocol](m11_benchmark.md).

## Предел идентифицируемости

Два независимых измерения одной и той же величины, несовместимые с учётом погрешностей, доказывают лишь противоречие с моделью ошибок. Без дополнительной информации нельзя однозначно установить, какое верно: неисправен первый, второй, оба, калибровка, временная привязка или модель. Даже три наблюдения не образуют большинство, если они разделяют IMU, общую карту, калибровку или одинаковый тип систематической ошибки. История фильтра — полезный prior, но не независимый третий датчик, если содержит вклад проверяемого источника.

Не смешивать:
- R: условная погрешность измерения при выбранной модели, Q: процессная погрешность, P: погрешность оценки;
- t: эвристическое доверие; только при отдельной калибровке можно интерпретировать как вероятность исправности;
- наблюдаемость, доступность и integrity risk. Последний требует явно заданных моделей отказа и калиброванных вероятностей.

Для двух сопоставимых оценок в общей координатной карте и времени остаток d=x1-x2 имеет ковариацию S=P1+P2-P12-P21 (для линейной разности). Проверка d^T S^-1 d выявляет несогласованность при корректной модели S. Для разных H, времени и неполных наблюдений сравниваем только общие наблюдаемые компоненты/интервалы, учитываем корреляцию и преобразование. Не делаем автоматического вывода о виновнике.

## Кандидаты

| Метод | Что решает | Ограничение |
|---|---|---|
| NIS, whitened residuals, parity/observer tests | обнаружение противоречия | prior может быть загрязнён, не доказывает виновника |
| MMAE / IMM с режимами отказа | вероятности конкурирующих моделей, переходы деградации и восстановления | требует правдоподобий и переходов, откалиброванных вне теста; обычный motion-mode IMM ещё не fault-mode IMM |
| Multiple Hypothesis Solution Separation (MHSS) | сравнение решения со всеми источниками и решений с исключёнными физическими группами | нельзя считать ветви независимыми, проверять наблюдаемость каждой; стоимость и покрытие гипотез ограничены |
| Covariance Intersection (CI) | объединение согласованных Gaussian tracks с неизвестной корреляцией | не исправляет смещение/противоречие; общая система отсчёта и наблюдаемые компоненты обязательны |
| Covariance Union (CU), set-membership или сохранение смеси | консервативное представление несовместимых правдоподобных альтернатив | широкий охват вместо ложной точности, условные гарантии только при верной модели |
| Switchable constraints / max mixtures / robust loss | подавление выбросов в опциональном графовом backend | сам по себе robust loss не определяет источник отказа и не гарантирует integrity |

При двух группах A/B минимум проверяем H0 (оба исправны), HA (A неисправен), HB (B неисправен), H_AB/unknown (совместный отказ, модель неверна, либо нет достаточной информации). Параллельные оценки могут разделять начальный prior; исключение должно удалять зависимые продукты и учитывать прежний вклад отключаемого источника в state history. Не выдавать обычный fused posterior за независимый reference. Вариант с ограниченным checkpoint/replay должен явно отражать неполноту удаления истории.

Вероятностное сравнение: p(H_j | Z) пропорционально p(Z | H_j) p(H_j); все гипотезы сравнивают одну и ту же наблюдаемую последовательность Z, включая исключённые измерения через модель отказа. Нельзя сравнивать напрямую произведения likelihood по различным количествам данных. В многомодальном случае сохранить отдельные состояния и ковариации. Усреднение по несовместимым модам может дать положение, которое не соответствует ни одному допустимому решению.

При 3–4 независимых группах целесообразно начать с nominal и leave-one-group-out при предположении одного отказа. Общие причины, множественные отказы и неизвестная гипотеза не исключаются без явного ограничения. Сначала дешёвые проверки (freshness, covariance, saturation, timing, quality, rank, common-frame residual), затем ограниченный банк гипотез или replay по подозрению, не постоянно 2^N. Детерминированные пределы памяти/CPU, срок жизни гипотез, запаздывание обнаружения и возврат. Без достаточного подтверждения не переключать на одну гипотезу автоматически. Выход: состояние, covariance/mixture, observable mask, health/ambiguity, bounded prediction horizon; независимый consumer решает ограничение скорости или остановку. С одним достаточным источником отсутствие peer не повод запретить измерения; с одним gyro перевод не наблюдаем.

## Применимость к роботам

Физические зависимости задаются конфигурацией. Дифференциальная база: энкодеры и gyro проверяют yaw, ускорения — изменение скорости; симметричный постоянный slip не наблюдаем без независимой скорости. Mecanum: допускает lateral velocity, не вводить принудительное vy=0. Квадрокоптер: полная SE(3), bias, attitude; planar gravity gate не универсален. Четвероногий робот: foot contact и кинематика суставов — сменный модельный источник, скольжение контакта и смена опор; contact-aided invariant EKF — кандидат, не обязательный IMU-centric backend. Не использовать внутренние данные симулятора как измерения реального датчика, если отсутствует явная модель сенсора.

## Протокол эксперимента (после baseline)

1. Закрыть nominal capture/replay и текущие регрессии M11. Фиксировать версия, калибровка, физическая lineage, геометрия/время и mask.
2. Отдельный development и held-out наборы: несколько seed, роботы/карты, типы датчиков, реальные dropout/occlusion/slip и явно маркированные normalized injections. Включить конфликт двух групп A/B без независимого третьего, A-only, B-only, both/common-mode, восстановление и смену режима.
3. Сравнить текущий EKF/UKF + existing M5 gate с fault-mode bank/solution separation и консервативным uncertainty/ambiguity выходом. Измерить не только ATE/RPE, но false isolation, missed detection, false-valid, coverage, detection/recovery latency, NIS/NEES where valid, calibration curves for actual modeled probabilities, CPU/RSS/p95/p99. Не считать отказ от сложных участков победой. Не переносить вероятности/пороги из идеального Gazebo на hardware.
4. Применение модели и параметры допустимы только в пределах заявленных условий. Универсальной гарантии правильной оценки произвольной траектории с двумя неисправными источниками не существует. M12 — ручная проверка реальных шумов/температуры/установки и нагрузок, не автоматический релиз.

## Источники

- Uhlmann, 2003, [Covariance consistency methods for fault-tolerant distributed data fusion](https://www.sciencedirect.com/science/article/pii/S1566253503000368).
- [Distributed Multisensor Data Fusion under Unknown Correlation and Data Inconsistency](https://www.mdpi.com/1424-8220/17/11/2472), Sensors 2017.
- [Navigation Algorithm-Agnostic Integrity Monitoring based on Solution Separation with Constrained Computation Time and Sensor Noise Overbounding](https://doi.org/10.1007/s10846-022-01692-3), 2022.
- [A fault-tolerant sensor fusion in mobile robots using multiple model Kalman filters](https://www.sciencedirect.com/science/article/pii/S0921889022002329).
- Sünderhauf, Protzel, [Switchable Constraints for Robust Pose Graph SLAM](https://nikosuenderhauf.github.io/projects/switchableConstraints/), 2012.
- Hartley et al., [Contact-Aided Invariant Extended Kalman Filtering for Robot State Estimation](https://arxiv.org/abs/1904.09251).
- [ANYbotics ANYmal C simplified description](https://github.com/ANYbotics/anymal_c_simple_description) — full official simulation/control restricted to research community; [Unitree Go2 community Gazebo Sim candidate](https://github.com/abutalipovvv/go2_ros2_sim_py), requires actual pinned license/build/control/sensor feasibility check. Fifth platform exploratory, does not redefine accepted four-platform M11 without owner decision.
