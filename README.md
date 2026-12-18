# ЛР 5 — вариант 9: маркировка упакованных изделий

Восьмисостояний автомат упаковочной линии: `switch`, таблица переходов с указателями
на функции и паттерн State для ISO C90. Ввод-вывод отделён, модель установки отвечает
на управляющие сигналы; сценарии проверяют нормальный цикл и отказ проверки маркировки.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build
ctest --test-dir build --output-on-failure
./build/isaev_marking
```

См. [отчёт](docs/REPORT.md) и редактируемую диаграмму `diagrams/marking.drawio`.
