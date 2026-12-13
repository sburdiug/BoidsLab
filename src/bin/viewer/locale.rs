use std::{borrow::Cow, cell::Cell};

// Keep language independent of the scene so opening a preset doesn't reset it.
thread_local! {
    static UKRAINIAN: Cell<bool> = const { Cell::new(true) };
}

pub(super) fn ukrainian() -> bool {
    UKRAINIAN.get()
}

pub(super) fn toggle() {
    UKRAINIAN.set(!ukrainian());
}

pub(super) fn tr(text: &str) -> Cow<'_, str> {
    if !ukrainian() {
        return Cow::Borrowed(text);
    }
    Cow::Borrowed(match text {
        "Simulation paused. Resize the window to at least 1000 x 688." => {
            "Пауза. Збільште вікно щонайменше до 1000 × 688."
        }
        "2D / fixed-step core" => "2D / сталий крок",
        "3D · Experimental" => "3D · Експериментальний",
        "Back to 2D" => "Повернутися до 2D",
        "Terrain" => "Рельєф",
        "Fields" => "Поля",
        "Inspector" => "Огляд",
        "Placement Z (m)" => "Висота Z (м)",
        "Top view" => "Вигляд згори",
        "Import Blender OBJ in Terrain" => "Імпорт OBJ із Blender у «Рельєф»",
        "Shift + wheel changes altitude" => "Shift + колесо змінює висоту",
        "Drop OBJ here or enter file path" => "Перетягніть OBJ або вкажіть шлях",
        "Scale (m/unit)" => "Масштаб (м/од.)",
        "Import OBJ" => "Імпортувати OBJ",
        "Plain + blocks" => "Рівнина й блоки",
        "Ceiling Z (m)" => "Верхня межа Z (м)",
        "Set ceiling" => "Задати межу",
        "Import starts a new 3D scene" => "Імпорт створює нову 3D-сцену",
        "Length Y (m)" => "Довжина Y (м)",
        "Height Z (m)" => "Висота Z (м)",
        "Vx (m/s)" => "Vx (м/с)",
        "Vy (m/s)" => "Vy (м/с)",
        "Vz (m/s)" => "Vz (м/с)",
        "Remove last field" => "Видалити останнє поле",
        "Clearance" => "До поверхні",
        "Focus agent" => "Наблизити агента",
        "Select an agent or press F11" => "Оберіть агента або натисніть F11",
        "View sphere [F9]" => "Сфера огляду [F9]",
        "Only selected group" => "Лише вибрана група",
        "Click an agent · F11 next · F9 view sphere" => {
            "Оберіть агента · F11 далі · F9 сфера огляду"
        }
        "Click to place field at Z" => "Клацніть для розміщення поля на висоті Z",
        "Click a destination at Z" => "Клацніть точку призначення на висоті Z",
        "RMB orbit · MMB pan · Wheel zoom · Shift + wheel Z · Esc" => {
            "ПКМ обертання · СКМ зсув · Колесо зум · Shift + колесо Z · Esc"
        }
        "Pause before adding a group" => "Поставте на паузу, щоб додати групу",
        "Position XYZ (m)" => "Позиція XYZ (м)",
        "Velocity (m/s)" => "Швидкість (м/с)",
        "Avoidance XYZ" => "Обхід XYZ",
        "Click or drag to set the target sphere" => {
            "Клацніть або протягніть, щоб задати сферу збору"
        }
        "Move camera above placement altitude" => "Підніміть камеру вище площини або зменште Z",
        "Check axis and scale, then import" => {
            "Перевірте вісь та масштаб і натисніть «Імпортувати OBJ»"
        }
        "Check target, altitude or spacing" => "Перевірте ціль, висоту або інтервал",
        "Check spawn position, size and altitude" => "Перевірте старт, розмір групи та висоту",
        "Check OBJ size and scale" => "Перевірте розмір OBJ і масштаб",
        "Simplify OBJ to 250000 triangles" => "Зменште кількість трикутників до 250 000",
        "Invalid OBJ geometry" => "Хибна геометрія OBJ",
        "Invalid 3D profile" => "Хибний профіль 3D",
        "Invalid wind or noise volume" => "Хибні параметри поля вітру або шуму",
        "Invalid ceiling" => "Хибна верхня межа",
        "Ceiling intersects a body, start or target" => {
            "Верхня межа перетинає агента, старт або ціль"
        }
        "Body overlaps terrain or another agent" => "Агент перетинає рельєф або іншого агента",
        "New scene" => "Нова сцена",
        "Reset view" => "Скинути вид",
        "Fit scene" => "Уся сцена",
        "Paused" => "Пауза",
        "Running" => "Запущено",
        "Stopped" => "Зупинено",
        "Moving" => "У русі",
        "Hovering" => "Очікують",
        "Arrived" => "Прибули",
        "Terminated" => "Вибули",
        "moving" => "у русі",
        "arrived" => "прибув",
        "terminated" => "вибув",
        "Inside" => "У крузі",
        "In sphere" => "У сфері",
        "Stopped outside" => "Зупинились зовні",
        "Target inside solid · agents brake at the surface" => {
            "Ціль усередині об’єкта · агенти гальмують біля поверхні"
        }
        "Only the last point can be inside an obstacle" => {
            "Лише кінцева точка може бути всередині перешкоди"
        }
        "time" => "час",
        "step" => "крок",
        "Step" => "Крок",
        "contacts" => "контактів",
        "Clear scene?" => "Очистити?",
        "s" => "с",
        "m" => "м",
        "m/s" => "м/с",
        "km/h" => "км/год",
        "Speed" => "Швидкість",
        "Zoom" => "Масштаб",
        "Lag" => "Затримка",
        "PLAYBACK" => "ВІДТВОРЕННЯ",
        "Pause [F5]" => "Пауза [F5]",
        "Run [F5]" => "Пуск [F5]",
        "Continue" => "Далі",
        "Step [F6]" => "Крок [F6]",
        "Restart [F8]" => "Рестарт [F8]",
        "Run" => "Пуск",
        "Pause" => "Пауза",
        "Stop" => "Стоп",
        "Restart" => "Рестарт",
        "Stop [F7]" => "Стоп [F7]",
        "LIVE SWARM CONTROL" => "КОМАНДИ РОЮ",
        "Fly [V]" => "Рух [V]",
        "Gather [G]" => "Збір [G]",
        "Spread [B]" => "Розсів [B]",
        "Inspect [I]" => "Огляд [I]",
        "Follow [L]" => "Слід [L]",
        "Hover" => "Чекати",
        "Free flight" => "Вільний рух",
        "Free Boids" => "Вільний рій",
        "Route width (m)" => "Ширина (м)",
        "Neighbor gap (m)" => "Інтервал (м)",
        "Target radius (m)" => "Радіус цілі (м)",

        "Group" => "Група",
        "New group" => "Нова група",
        "Click the starting center" => "Клацніть центр старту на полі",
        "Flight" => "Рух",
        "Swarm" => "Рій",
        "Scene" => "Сцена",
        "Preset" => "Файли",
        "No groups" => "Груп немає",
        "No group selected" => "Групу не вибрано",
        "Prev" => "Назад",
        "Next" => "Далі",
        "None" => "Зняти",
        "Add [A]" => "Додати [A]",
        "Edit" => "Змінити",
        "Delete" => "Видалити",
        "Respawn" => "Заново",
        "Pause [F5] to edit or delete" => "Пауза [F5] для змін",
        "Edit profile in Flight or Swarm" => "Профіль у вкладках «Рух» і «Рій»",
        "Respawn uses the initial center" => "Повтор із початкового центру",
        "Revert profile" => "Відновити",
        "Apply profile" => "Застосувати",
        "React" => "Реакція",
        "Avoid" => "Обхід",
        "Ignore" => "Ігнор",
        "Save / assign" => "Зберегти",
        "Assign path" => "Призначити",
        "Agents" => "Агенти",
        "agents" => "агентів",
        "Seed" => "Зерно",
        "Radius (m)" => "Радіус (м)",
        "radius" => "радіус",
        "Spawn radius (m)" => "Радіус старту (м)",
        "Speed (m/s)" => "Швидкість (м/с)",
        "Scene step (s)" => "Крок сцени (с)",
        "Boids response" => "Відгук рою",
        "Separation weight" => "Вага розділення",
        "Alignment weight" => "Вага вирівнювання",
        "Cohesion weight" => "Вага згуртування",
        "View radius (m)" => "Радіус огляду (м)",
        "Separation (m)" => "Розділення (м)",
        "Body radius (m)" => "Радіус тіла (м)",
        "Obstacle gap (m)" => "Зазор (м)",
        "Obstacle weight" => "Вага обходу",
        "Route centering" => "Центрування",
        "Route cohesion" => "Згуртованість",
        "Goal weight" => "Вага команди",
        "Weights" => "Ваги",
        "Weight" => "Вага",
        "Rectangle [O]" => "Бар’єр [O]",
        "Wind [W]" => "Вітер [W]",
        "Noise [N]" => "Шум [N]",
        "Route [P]" => "Шлях [P]",
        "Apply object" => "Застосувати",
        "Clear objects" => "Очистити",
        "Width X (m)" => "Ширина X (м)",
        "Height Y (m)" => "Висота Y (м)",
        "Angle deg" => "Кут (°)",
        "Wind width (m)" | "Noise width (m)" => "Ширина зони (м)",
        "Wind length (m)" | "Noise length (m)" => "Довжина (м)",
        "Wind speed (m/s)" => "Вітер (м/с)",
        "Noise sigma (m)" => "σ шуму (м)",

        "Empty scene" => "Порожня сцена",
        "Coursework" => "Курсова",
        "Select a map to apply" => "Оберіть карту для запуску",
        "No contacts" => "Без контактів",
        "Group size" => "Розмір групи",
        "Contact" => "Контакт",
        "Add agents" => "Додати агентів",
        "Gather" => "Збір",
        "With avoidance" => "З обходом",
        "Without avoidance" => "Без обходу",
        "Avoidance on" => "З обходом",
        "Avoidance off" => "Без обходу",
        "Click again to replace the current scene" => "Клацніть ще раз, щоб замінити поточну сцену",
        "Click again to clear the scene" => "Клацніть ще раз, щоб очистити сцену",
        "Draw wall" => "Стіна",
        "Thickness (m)" => "Товщина (м)",
        "Cancel [Esc]" => "Скасувати [Esc]",
        "Drag to draw · Shift for a straight wall · Esc to cancel" => {
            "Проведіть мишею · Shift — пряма стіна · Esc — скасувати"
        }
        "Wall added" => "Стіну додано",
        "Wall cancelled" => "Створення стіни скасовано",
        "Drag on the canvas to draw a wall" => "Проведіть мишею по полю, щоб додати стіну",
        "Enter a positive wall thickness" => "Введіть товщину стіни, більшу за нуль",
        "Wall too long. Use shorter strokes" => "Стіна задовга. Малюйте коротшими відрізками",
        "Draw a wall by dragging on the field" => "Протягніть мишею по полю, щоб додати стіну",
        "Wall width (m)" => "Товщина (м)",
        "Add a group or open an example" => "Додайте групу або відкрийте приклад",
        "Saved scenes" => "Збережені сцени",
        "Open examples" => "До прикладів",
        "EXAMPLES" => "ПРИКЛАДИ",
        "Examples" => "Приклади",
        "Replace scene?" => "Замінити сцену?",
        "Load example" => "Відкрити",
        "Confirm" => "Підтвердити",
        "Cancel" => "Скасувати",
        "Open field" => "Відкрите поле",
        "Rotated block" => "Повернутий блок",
        "Staggered blocks" => "Зміщені блоки",
        "Narrow gate" => "Вузький прохід",
        "Experiment file" => "Файл досліду",
        "Steps to save" => "Кількість кроків",
        "Save recipe" => "Зберегти",
        "Open recipe" => "Відкрити",
        "Demo A" => "Приклад A",
        "Demo B" => "Приклад B",
        "Environment" => "Середовище",
        "Experiment" => "Дослід",
        "Scene preset file" => "Файл сцени",
        "Save new" => "Новий файл",
        "Load" => "Завантажити",
        "Environment + saved paths" => "Середовище та збережені шляхи",
        "Groups and commands stay" => "Групи й команди збережуться",
        "Saved. Groups were not included." => "Сцену збережено без груп.",
        "Loaded. Groups and commands kept." => "Сцену завантажено. Групи й команди збережено.",
        "Saved start recipe" => "Стартові умови збережено",

        "(0, 0) m" => "(0, 0) м",
        "Grid" => "Сітка",
        "Wind" => "Вітер",
        "Noise" => "Шум",
        "Obstacle" => "Перешкода",
        "Group area" => "Зона групи",
        "Rotate, then click to place" => "Поверніть і клацніть для розміщення",
        "Height: click, then rotate" => "Клацніть для вибору висоти й поверніть",
        "Click to add group" => "Клацніть, щоб додати групу",
        "Width: release, then choose height" => "Відпустіть кнопку й виберіть висоту",
        "Size preview" => "Попередній розмір",
        "AGENT INSPECTOR" => "ВЛАСТИВОСТІ АГЕНТА",
        "Position" => "Позиція",
        "Measured" => "Вимір",
        "Ground" => "Сумарна",
        "Air" => "Власна",
        "Visible agents" => "Видимі агенти",
        "Body radius" => "Радіус тіла",
        "Waypoint" => "Точка шляху",
        "Esc: clear / F11: next" => "Esc — зняти / F11 — далі",
        "SCENE OBJECT" => "ОБ’ЄКТ СЦЕНИ",
        "Rectangle obstacle" => "Прямокутна перешкода",
        "Wind field" => "Поле вітру",
        "Measurement noise" => "Шум вимірювання",
        "Center" => "Центр",
        "Width" => "Ширина",
        "Length" => "Довжина",
        "Angle" => "Кут",
        "Sigma" => "Сигма",
        "Drag round handle to rotate." => "Поворот — тягніть за коло.",
        "Scene: edit / Apply object." => "«Сцена» → «Застосувати».",
        "Alt-click: overlapping objects" => "Alt + клік — інший об’єкт",
        "F12 · Select a live agent" => "F12 · Оберіть живого агента",
        "Free Boids, no objects or fields" => "Вільний рій, чисте поле",
        "tick" => "крок",
        "Separation" => "Розділення",
        "Alignment" => "Вирівнювання",
        "Cohesion" => "Згуртування",
        "Desired heading" => "Бажаний напрямок",
        "Next heading before contact" => "Новий напрямок до контакту",
        "neighbors" => "сусідів",
        "Rule vectors are unitless" => "Вектори правил безрозмірні",
        "view" => "огляд",
        "F12 · Explain Free Boids" => "F12 · Пояснити рух рою",
        "Paused · Check settings and press F8" => "Пауза · Перевірте дані й натисніть F8",
        "Rotate with mouse · Click to place · Esc to cancel" => {
            "Миша — поворот · Клік — розмістити · Esc — скасувати"
        }
        "Set group parameters and click the starting center" => {
            "Задайте параметри групи й виберіть центр старту"
        }
        "A — add group · Click to inspect · F9 — neighbors" => {
            "A — додати групу · Клік — огляд · F9 — сусіди"
        }
        "Drag toward the destination, then release" => {
            "Потягніть у напрямку цілі й відпустіть кнопку"
        }
        "Drag to draw the target circle" => "Окресліть мишею круг збору",
        "Set the neighbor gap or drag to choose it" => {
            "Задайте інтервал між сусідами в полі або рухом миші"
        }
        "Hold the left mouse button to lead the group" => {
            "Ведіть групу, утримуючи ліву кнопку миші"
        }
        "Drag for width · Click for height · Rotate and click" => {
            "Потягніть у ширину · Клік — висота · Поворот і клік"
        }
        "Set wind speed · Draw the area and rotate" => {
            "Задайте швидкість вітру · Окресліть і поверніть зону"
        }
        "Set noise sigma · Draw the area and rotate" => {
            "Задайте σ шуму · Окресліть і поверніть зону"
        }
        "Click to add points · Backspace to undo · Enter to save" => {
            "Клік — точка · Backspace — видалити · Enter — зберегти"
        }
        "Pan: right drag / arrows · Zoom: wheel / ± · F10: reset · Esc: inspect" => {
            "Зсув — ПКМ/стрілки · Зум — колесо/± · F10 — скинути · Esc — огляд"
        }
        _ => return message(text),
    })
}

// Translate stored notices at draw time. User-provided names and system errors stay intact.
fn message(text: &str) -> Cow<'_, str> {
    if let Some(rest) = text.strip_prefix("Loaded ")
        && let Some((name, steps)) = rest
            .strip_suffix(" steps")
            .and_then(|s| s.rsplit_once(" · "))
    {
        return format!("Завантажено {name} · кроків {steps}").into();
    }
    if let Some((head, body)) = text.split_once(": ") {
        let prefix = match head {
            "Save failed" => "Помилка збереження",
            "Load failed" => "Помилка завантаження",
            "Command rejected" => "Команду відхилено",
            "Path saved; assignment failed" => "Шлях збережено, але не призначено",
            "Restart rejected" => {
                if let Some(reason) = body.strip_suffix(". Previous scene kept.") {
                    return format!(
                        "Не вдалося перезапустити. Попередню сцену збережено. {}",
                        tr(reason)
                    )
                    .into();
                }
                "Не вдалося перезапустити"
            }
            _ => {
                if let Some(line) = head.strip_prefix("line ") {
                    return format!("Рядок {line}. {}", tr(body)).into();
                }
                return text.into();
            }
        };
        return format!("{prefix}. {}", tr(body)).into();
    }
    if let Some(label) = text.strip_prefix("Invalid ") {
        return format!("Хибне значення «{}»", tr(label)).into();
    }
    if let Some(group) = text.strip_prefix("To group ") {
        return format!("До групи {group}").into();
    }
    if let Some((id, rest)) = text.strip_prefix('G').and_then(|s| s.split_once(" / "))
        && let Some((count, hash)) = rest.split_once(" agents / ")
    {
        return format!("G{id} / агентів {count} / {hash}").into();
    }
    if let Some(path) = text.strip_prefix("Path ") {
        return format!("Шлях {path}").into();
    }
    Cow::Borrowed(match text {
        "Group deleted" => "Групу видалено",
        "Group respawned at start" => "Групу створено заново на старті",
        "Select a group first" => "Спочатку виберіть групу",
        "Pause and select a group to remove it" => {
            "Для видалення поставте на паузу й виберіть групу"
        }
        "Pause and select a group to respawn it" => {
            "Для перезапуску поставте на паузу й виберіть групу"
        }
        "Pause and select a group to edit its profile" => {
            "Для зміни профілю поставте на паузу й виберіть групу"
        }
        "Only seeded groups can respawn" | "only seeded groups can be regenerated" => {
            "Відтворити можна лише групи із заданим зерном"
        }
        "Applied to current state. Restart reuses seed with this profile." => {
            "Зміни застосовано. Після перезапуску збережуться зерно й новий профіль."
        }
        "Group count must be positive" => "У групі має бути хоча б один агент",
        "radius / gap" => "Радіус або інтервал",
        "corridor width" => "Ширина коридору",
        "Choose a nonzero height, then click" => "Виберіть ненульову висоту й клацніть",
        "Drag horizontally to choose the width" => "Потягніть по горизонталі, щоб задати ширину",
        "Choose a scene object tool" => "Виберіть інструмент на вкладці «Сцена»",
        "Angle must be finite" | "angle must be finite" => "Кут має бути скінченним",
        "Selected object type changed" => "Тип вибраного об’єкта змінився",
        "Pause before loading a preset." => "Для вибору карти натисніть F5",
        "Pause before opening an experiment" => "Поставте на паузу перед відкриттям досліду",
        "An experiment requires one seeded Free Boids group" => {
            "Потрібна одна група вільного рою із заданим зерном"
        }
        "An experiment requires one seeded Free Boids group in an empty scene" => {
            "Потрібна одна група вільного рою із заданим зерном на порожній сцені"
        }
        "steps" | "experiment steps" => "Кількість кроків",
        "experiment name or horizon" => "Назва або тривалість досліду",
        "Experiment file is too large" => "Файл досліду завеликий",
        "Unsupported experiment format or model version" => {
            "Невідомий формат досліду або версія моделі"
        }
        "Missing experiment name" => "Немає назви досліду",
        "Missing experiment steps" => "Не вказано кількість кроків",
        "Expected command flock" => "Очікується команда flock",
        "Missing spawn" => "Немає стартових умов",
        "Missing profile" => "Немає профілю",
        "Unexpected experiment fields" => "Зайві поля у файлі досліду",
        "Missing or invalid experiment number" => "Пропущено число або введено некоректне значення",
        "not a supported scene preset (expected SWARM_SCENE_V1)" => {
            "Невідомий формат сцени, потрібен SWARM_SCENE_V1"
        }
        "empty line" => "Порожній рядок",
        "invalid number" => "Хибне число",
        "missing rectangle coordinates" => "Немає координат прямокутника",
        "unknown entry or wrong number of values" => "Невідомий запис або хибна кількість значень",

        "playback speed must be finite and positive" => {
            "Швидкість відтворення має бути скінченною й додатною"
        }
        "invalid elapsed frame time" => "Хибна тривалість кадру",
        "position must be finite" => "Координати мають бути скінченними",
        "direction must be finite and nonzero" => {
            "Вектор напрямку має бути скінченним і ненульовим"
        }
        "set a route before following it" => "Спочатку задайте шлях",
        "command direction must be finite and nonzero" => {
            "Вектор команди має бути скінченним і ненульовим"
        }
        "neighbor gap must be between 2.6 * body radius and view radius" => {
            "Інтервал між сусідами має бути від 2,6 радіуса тіла до радіуса огляду"
        }
        "gathering region must be finite with positive radius" => {
            "Для збору потрібні скінченні координати та додатний скінченний радіус"
        }
        "add a group before issuing a command" => "Додайте групу перед поданням команди",
        "invalid motion parameters, radii, or rule weights" => {
            "Хибні параметри руху, радіуси або ваги правил"
        }
        "obstacle touches a living agent" => "Перешкода торкається живого агента",
        "obstacle covers an active group target" => "Перешкода перекриває ціль групи",
        "unknown obstacle" => "Невідома перешкода",
        "unknown wind field" => "Невідоме поле вітру",
        "unknown noise field" => "Невідоме поле шуму",
        "unknown group" => "Невідома група",
        "unknown target group" => "Невідома цільова група",
        "unknown source group" => "Невідома вихідна група",
        "unknown path" => "Невідомий шлях",
        "unknown agent" => "Невідомий агент",
        "add a group before assigning a route" => "Додайте групу перед призначенням шляху",
        "target touches the obstacle" => "Ціль торкається перешкоди",
        "target coordinates exceed the numerical range" => {
            "Координати цілі за межами числового діапазону"
        }
        "cannot place agents without overlap; reduce count or increase spawn radius" => {
            "Бракує місця. Зменште кількість агентів або збільште радіус старту"
        }
        "calculation exceeded the supported numerical range" => {
            "Результат обчислення за межами числового діапазону"
        }
        "wind speed and velocity do not match" => "Швидкість вітру не відповідає довжині вектора",
        "wind speed must be finite and nonnegative" => {
            "Швидкість вітру має бути скінченною й невід’ємною"
        }
        "wind velocity must be finite" => "Вектор швидкості вітру має бути скінченним",
        "position noise must be finite and nonnegative" => {
            "Рівень шуму має бути скінченним і невід’ємним"
        }
        "own-group interaction is always React" => "У межах своєї групи завжди діє режим «Реакція»",
        "time step is scene-wide; restart an empty scene to change it" => {
            "Крок часу спільний. Щоб змінити його, перезапустіть порожню сцену"
        }
        "rectangle needs finite coordinates and positive dimensions" => {
            "Прямокутник потребує скінченних координат і додатних розмірів"
        }
        "rectangle is too small at these coordinates" => "Прямокутник замалий для цих координат",
        "time step belongs to the scene" | "all groups must share the scene time step" => {
            "Усі групи мають спільний крок часу для сцени"
        }
        "new body radius overlaps a live body or obstacle" => {
            "З таким радіусом тіло перетинає іншого агента або перешкоду"
        }
        "route needs finite points and a positive radius" => {
            "Для шляху потрібні скінченні координати точок і додатний радіус"
        }
        "at least one agent is required" => "Потрібен хоча б один агент",
        "initial agents must be moving" => "На старті агенти мають рухатися",
        "initial agent bodies overlap or touch" => {
            "На старті тіла агентів перетинаються або торкаються"
        }
        "spawn count/radius must be positive and center finite" => {
            "Кількість і радіус старту мають бути додатними, а координати центру скінченними"
        }
        "agent count cannot be allocated" => "Бракує пам’яті для агентів",
        "group cannot be allocated" => "Бракує пам’яті для групи",
        _ => text,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn switching_retranslates_stored_status_and_preserves_experiment_names() {
        let status = "Loaded Wind: Поле · Group · 600 steps";
        assert!(ukrainian());
        assert_eq!(tr(status), "Завантажено Wind: Поле · Group · кроків 600");
        assert_eq!(tr("Gather [G]"), "Збір [G]");
        toggle();
        assert_eq!(tr(status), status);
        assert_eq!(tr("Gather [G]"), "Gather [G]");
        toggle();
        assert_eq!(
            tr("G2 / 20 agents / ff207c82"),
            "G2 / агентів 20 / ff207c82"
        );
        assert_eq!(tr("To group 0 >"), "До групи 0 >");
        assert_eq!(tr("Wind.swarm"), "Wind.swarm");
    }

    #[test]
    fn notices_include_translated_causes_and_field_names() {
        assert_eq!(
            tr("Load failed: line 3: invalid number"),
            "Помилка завантаження. Рядок 3. Хибне число"
        );
        assert_eq!(
            tr("Command rejected: Invalid radius / gap"),
            "Команду відхилено. Хибне значення «Радіус або інтервал»"
        );
        for field in super::super::objects::OBJECT_LABELS {
            assert_ne!(tr(field), field);
            assert!(tr(&format!("Invalid {field}")).contains(tr(field).as_ref()));
        }
    }
}
