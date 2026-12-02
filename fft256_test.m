%% ============================================================
%%  fft256_uart_test.m
%%  256-Point FFT over UART : MATLAB <-> Zynq FPGA (DMA FFT path)
%%
%%  FLOW:
%%    1) MATLAB generates a 256-sample test signal (int16)
%%    2) Run this script (it waits for "READY"), then press PB4 (S4)
%%    3) MATLAB sends 256 samples as int16 little-endian (512 bytes)
%%    4) Board runs HW FFT (DMA), sends results between "BEGIN" and "END"
%%    5) MATLAB parses, plots, and compares with built-in fft() (golden)
%% ============================================================
clear; clc;

%% ---------------- USER CONFIG ----------------
port = "COM4";        % board COM port (Device Manager)
baud = 115200;        % must match the board UART baud
N    = 256;           % FFT size (256-point)

%% ---------------- 1) GENERATE TEST SIGNAL ----------------
%   'cosine'    : cosine at bin 2          (peak at bin2 and bin254)
%   'square'    : +/-16384 square wave     (odd bins only)
%   'delta'     : impulse at n=0           (flat spectrum)
%   'mixed'     : cos(bin1) + cos(bin3)
%   'multitone' : cos(bin30) + cos(bin34)  (board's MultiTone demo)
wave = "mixed";

n = 0:N-1;
switch wave
    case "cosine"
        x = 16384 * cos(2*pi*2*n/N);
    case "square"
        x = [16384*ones(1,N/2), -16384*ones(1,N/2)];
    case "delta"
        x = zeros(1,N);  x(1) = 32767;
    case "mixed"
        x = 12000*cos(2*pi*1*n/N) + 8000*cos(2*pi*3*n/N);
    case "multitone"
        x = 8000*cos(2*pi*30*n/N) + 8000*cos(2*pi*34*n/N);
    otherwise
        error("unknown wave");
end

x = round(x);
x = max(min(x, 32767), -32768);
x = int16(x);
fprintf("Generated '%s' signal (%d samples).\n", wave, N);

%% ---------------- 2) OPEN SERIAL PORT ----------------
sp = serialport(port, baud, "Timeout", 15);
configureTerminator(sp, "LF");
flush(sp);
disp("=> Now press PB4 (S4) on the board. Waiting for READY...");

%% ---------------- 3) WAIT FOR "READY" ----------------
while true
    line = readline(sp);
    if ismissing(line); continue; end
    line = strtrim(line);
    fprintf("[board] %s\n", line);
    if contains(line, "READY"); break; end
end

%% ---------------- 4) SEND 256 SAMPLES (int16 LE) ----------------
write(sp, x, "int16");
fprintf("Sent %d int16 samples (%d bytes).\n", N, N*2);

%% ---------------- 5) RECEIVE RESULTS (BEGIN ... END) ----------------
while true
    line = strtrim(readline(sp));
    if contains(line, "BEGIN"); break; end
end

Y = zeros(N,2);
for i = 1:N
    line = strtrim(readline(sp));
    v = sscanf(line, "%d,%d");
    if numel(v) < 2
        error("parse error at bin %d: '%s'", i-1, line);
    end
    Y(i,:) = v(:)';
end

while true
    line = strtrim(readline(sp));
    if contains(line, "END"); break; end
end

re = Y(:,1);  im = Y(:,2);
mag = sqrt(re.^2 + im.^2);

%% ---------------- 6) GOLDEN COMPARE ----------------
golden = fft(double(x(:)));
gmag   = abs(golden);
fprintf("\n--- HW vs MATLAB golden ---\n");
fprintf("max |re error|  = %.2f\n", max(abs(re - real(golden))));
fprintf("max |im error|  = %.2f\n", max(abs(im - imag(golden))));
fprintf("max |mag error| = %.2f\n", max(abs(mag - gmag)));

%% ---------------- 7) PLOT ----------------
figure("Name","256pt FFT over UART (DMA)","Color","w");
subplot(3,1,1);
plot(0:N-1, double(x), "-");
title(sprintf("Input x[n]  (%s)", wave)); xlabel("n"); ylabel("amp");
grid on; xlim([0 N-1]);
subplot(3,1,2);
plot(0:N-1, mag, "-", "Color",[0 0.5 0.8]);
title("HW |X[k]|  (from FPGA, DMA)"); xlabel("k"); ylabel("|X|");
grid on; xlim([0 N-1]);
subplot(3,1,3);
plot(0:N-1, gmag, "-", "Color",[0.85 0.3 0]);
title("MATLAB golden |X[k]|"); xlabel("k"); ylabel("|X|");
grid on; xlim([0 N-1]);

%% ---------------- 8) CLEANUP ----------------
clear sp;
disp("Done. Serial port released.");
