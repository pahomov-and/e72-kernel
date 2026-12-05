[English](README.e72.md) | **Українська**

# Ядро Linux для Nokia E72 (RM-530, RapuYama)

Linux 6.12 для Nokia E72, яке завантажується з Symbian завантажувачем LinuxE72. У цьому репозиторії
лише ядро: драйвери, дерева пристроїв і конфігурації. Система навколо нього (збирання, коренева
файлова система, робочий стіл, середовище модема, інструменти, документація) — в окремому
репозиторії e72-linux.

## Звідки воно

Форк [fluffleswaffles/linux](https://github.com/fluffleswaffles/linux) на GitHub (який сам є форком
gregkh/linux), тож історія спільна з upstream і pull request можна надсилати назад. Історія гілки
`e72` знизу вгору:

| Шар | Коміти | Джерело |
|---|---|---|
| Linux 6.12 і платформа RapuYama (SoC E5/E6/E72): machine, clk, clocksource, irqchip, gpio, дисплей, soc, підтримка середовища модема | upstream | fluffleswaffles/linux, гілка `e5` до 60da92c73560, як є |
| Порт E72: верх RAM, secure watchdog, клавіатура, простій, батарея, таймер, вібро, wl1251, розкладка MDI | 13 | [NathansLab/nokia-e72-linux](https://github.com/NathansLab/nokia-e72-linux) `kernel/patches`, один коміт на патч, автора збережено |
| Міст SIM, дерева пристроїв, defconfig, cpufreq, заряджання і ліміт заряду, тактування ACodec, aloop для звуку через модем, акселерометр і магнітометр | 13 | e72-linux |

## Гілки

- `e72`: робоча гілка. Кожне ядро, що потрапляє на телефон, збирається з коміту тут і
  позначається тегом (`e72-YYYYMMDD[-n]`).
- Тематичні гілки для роботи в процесі; зливаються в `e72` після перевірки на телефоні.

## Збирання

```sh
make ARCH=arm CROSS_COMPILE=arm-linux-gnueabi- O=../build-e72-cell e72_cell_defconfig
make ARCH=arm CROSS_COMPILE=arm-linux-gnueabi- O=../build-e72-cell -j$(nproc) Image modules dtbs
```

- `e72_defconfig`: ядро робочого столу. `e72_cell_defconfig`: те саме плюс середовище модема
  (VMSPLIT_3G25, Phonet, ISI, MDI, модуль моста SIM, повне витіснення, HZ=1000).
- Дерева пристроїв: `arch/arm/boot/dts/nokia/` (`e72.dtb`, `e72-cell.dtb`, `e72-level.dtb`).
  Завантажувач читає `E:\Image` і `E:\e72.dtb`.
- У defconfig порожні, їх задає збирання системи: `CONFIG_INITRAMFS_SOURCE` (список initramfs) і
  `CONFIG_EXTRA_FIRMWARE`/`CONFIG_EXTRA_FIRMWARE_DIR` (прошивка і NVS wl1251, видобуті з вашого
  телефона, поширювати не можна).
- Завантажувач бере щонайбільше 16 МБ `Image` разом з initramfs.

## Як іти за upstream

`fluffleswaffles/linux` — віддалений репозиторій `upstream`; `e72` стоїть на його гілці `e5`:

```sh
git fetch upstream e5
git log --oneline e72..upstream/e5        # що є в upstream і немає в нас
git rebase upstream/e5 e72                # або merge, коли e72 вже використовують інші
```

Новіше ядро чи стабільні виправлення 6.12.y приходять так само, з гілки upstream: перенести `e72`
на неї, виправити те, що ламають зміни API, коміт за комітом, і перевірити на телефоні
(завантаження, дисплей, клавіатура, Wi-Fi, модем, SIM). Пам'ятайте про межу 16 МБ для `Image`.

## Pull request до upstream

Одна тема — один pull request, у гілці від `upstream/e5` (`git switch -c <тема> upstream/e5`,
потім `git cherry-pick` комітів), до fluffleswaffles/linux `e5`. Коміти порту E72 належать
Nathan Scheufele: вони йдуть в upstream від нього або з його згоди.

## Правила

- Одна логічна зміна на коміт; повідомлення пояснює чому, з доказами (значення регістрів,
  перевірки на телефоні, записи).
- Чужий код зберігає автора (`--author`) і вказує, звідки він.
- Нічого приватного: жодних прошивок, дампів ROM чи RAM, IMEI, ключів.

## Ліцензія

GPL-2.0, як і ядро Linux (`COPYING`).
