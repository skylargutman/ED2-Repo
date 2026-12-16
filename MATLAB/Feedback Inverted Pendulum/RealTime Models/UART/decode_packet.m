function [cart, pend, flags, valid] = decode_packet(raw_bytes)
%#codegen
% 12-byte measurement from the ESP32: A5 5A, cart int32 LE, pend int32 LE, flags, XOR(bytes 3..11).
% The UART read returns 12 bytes per step. They are added to a byte stream, which is searched for
% the newest A5 5A + valid XOR at any offset; a partial packet is kept for the next step.
% (fix_models_14, 2026-11-30: the old decoder only accepted a packet starting at byte 1 of each read,
% so one stray or lost byte - e.g. left in the Pi's UART buffer - misaligned every later read and the
% model ran blind on its initial values for the whole run.)
% No valid packet this step (valid = false) keeps the last good values.
persistent last_cart last_pend last_flags buf n
if isempty(last_cart)
    last_cart = 0; last_pend = 0; last_flags = 0;
    buf = zeros(1, 36, 'uint8'); n = 0;
end
b = uint8(raw_bytes(1:12));
b = b(:)';
if n > 24                      % keep the newest 24 bytes before appending
    buf(1:24) = buf(n-23:n); n = 24;
end
buf(n+1:n+12) = b; n = n + 12;

found = 0;
for i = 1:n-11
    if buf(i) == 165 && buf(i+1) == 90
        x = uint8(0);
        for k = i+2:i+10
            x = bitxor(x, buf(k));
        end
        if x == buf(i+11)
            found = i;         % keep searching: the newest packet wins
        end
    end
end
valid = boolean(found > 0);
if found > 0
    c = typecast(buf(found+2:found+5), 'int32');
    p = typecast(buf(found+6:found+9), 'int32');
    last_cart  = double(c(1));
    last_pend  = double(p(1));
    last_flags = double(buf(found+10));
    rest = n - (found + 11);   % bytes after the packet: start of the next one
    if rest > 0
        buf(1:rest) = buf(found+12:n);
    end
    n = rest;
elseif n > 11                  % no packet: keep only the last 11 bytes (a packet may start there)
    buf(1:11) = buf(n-10:n); n = 11;
end
cart  = last_cart;
pend  = last_pend;
flags = last_flags;
end
