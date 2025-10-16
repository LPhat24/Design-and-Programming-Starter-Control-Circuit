function espnow_plot()
    % --- KẾT NỐI SERIAL ---
    port = 'COM5';  % << Thay đổi cổng COM nếu cần
    baud = 115200;
    s = serialport(port, baud);
    configureTerminator(s, "LF");
    flush(s);

    t0 = datetime('now');

    % --- TẠO CỬA SỔ VẼ ĐỒ THỊ ---
    figure(1); clf;
    tiledlayout(5, 2);

    ax1  = nexttile; h1  = animatedline(ax1,  'Color','b');           title("RPM"); ylabel("v/phút");
    ax2  = nexttile; h2  = animatedline(ax2,  'Color','m');           title("Điện áp (V)");
    ax3  = nexttile; h3  = animatedline(ax3,  'Color','g');           title("Dòng điện (A)");
    ax4  = nexttile; h4  = animatedline(ax4,  'Color','r');           title("Công suất (W)");
    ax5  = nexttile; h5  = animatedline(ax5,  'Color','k');           title("Phanh (0/1)");
    ax6  = nexttile; h6  = animatedline(ax6,  'Color','b');           title("Start/Stop (0/1)");
    ax7  = nexttile; h7  = animatedline(ax7,  'Color','c');           title("Relay (0/1)");
    ax8  = nexttile; h8  = animatedline(ax8,  'Color',[0.5 0 0.5]);   title("LEDs (0/1)");
    ax9  = nexttile; h9  = animatedline(ax9,  'Color','g');           title("Trạng thái hệ thống (0/1/2)");
    ax10 = nexttile; h10 = animatedline(ax10, 'Color',[1 0.5 0]);     title("Cần số (P=2, N=1, D=0)");

    disp("Đang nhận dữ liệu từ ESP32 RX... Nhấn Ctrl+C để dừng.");

    while true
        try
            rawLine = readline(s);
            str = string(strtrim(rawLine));

            if ~isstring(str) || strlength(str) == 0
                continue;
            end

            % Chỉ xử lý nếu chuỗi chứa các trường bắt buộc
            if contains(str, "Brake:") && contains(str, "StartStop:")
                tNow = seconds(datetime('now') - t0);

                % Đọc và phân tích dữ liệu
                brakeVal     = double(contains(extractField(str, "Brake: "), "ON"));
                startStopVal = double(contains(extractField(str, "StartStop: "), "ON"));
                relayVal     = double(contains(extractField(str, "Relay: "), "ON"));

                rpmVal     = parseNumber(extractField(str, "RPM: "));
                voltVal    = parseNumber(extractField(str, "Voltage: "));
                currVal    = parseNumber(extractField(str, "Current: "));
                powerVal   = parseNumber(extractField(str, "Power: "));

                % Cần số (P/N/D)
                gearStr = extractField(str, "Gear: ");
                switch strtrim(gearStr)
                    case "P"
                        gearVal = 2;
                    case "N"
                        gearVal = 1;
                    case "D"
                        gearVal = 0;
                    otherwise
                        gearVal = -1;  % UNKNOWN
                end

                % Gộp LED
                ledsStr = extractField(str, "LEDs: ");
                ledVal = double(contains(ledsStr, "1") || contains(ledsStr, "2") || contains(ledsStr, "3"));

                % Trạng thái hệ thống
                stateStr = extractField(str, "State: ");
                switch strtrim(stateStr)
                    case "OFF"
                        stateVal = 0;
                    case "OLED_ON"
                        stateVal = 1;
                    case "POWER_ON"
                        stateVal = 2;
                    otherwise
                        stateVal = -1;
                end

                % Vẽ điểm dữ liệu
                addpoints(h1,  tNow, rpmVal);
                addpoints(h2,  tNow, voltVal);
                addpoints(h3,  tNow, currVal);
                addpoints(h4,  tNow, powerVal);
                addpoints(h5,  tNow, brakeVal);
                addpoints(h6,  tNow, startStopVal);
                addpoints(h7,  tNow, relayVal);
                addpoints(h8,  tNow, ledVal);
                addpoints(h9,  tNow, stateVal);
                addpoints(h10, tNow, gearVal);

                drawnow limitrate
            end

        catch ME
            warning("Lỗi đọc hoặc xử lý: %s", ME.message);
        end
    end
end

% ===== HÀM TÁCH GIÁ TRỊ CHUỖI =====
function val = extractField(str, startPat)
    try
        idx = strfind(str, startPat);
        if isempty(idx)
            val = "";
            return;
        end
        startIdx = idx(1) + strlength(startPat);
        rest = extractAfter(str, startIdx - 1);

        % Cắt tại dấu tab hoặc khoảng trắng
        sep = regexp(rest, '[\t ]', 'once');
        if isempty(sep)
            val = rest;
        else
            val = extractBefore(rest, sep);
        end

        val = strtrim(val);
    catch
        val = "";
    end
end

% ===== HÀM CHUYỂN ĐỔI SỐ =====
function num = parseNumber(str)
    try
        num = sscanf(str, "%f");
        if isempty(num)
            num = 0;
        end
    catch
        num = 0;
    end
end
