%interferance fit   https://www.ptsmake.com/practical-ultimate-guide-to-press-fit-calculations/
%https://pdf.sciencedirectassets.com/780428/3-s2.0-C2019002780X/3-s2.0-B9780128211021000111/main.pdf?X-Amz-Security-Token=IQoJb3JpZ2luX2VjEGEaCXVzLWVhc3QtMSJIMEYCIQCJcWr3Nyscu4%2BhsavWASsh715f0%2BLIfeSajj%2FiEw61ZQIhAPIZKDawvjE6HjUYC1XshhwiffDJEY3imRZKsAcZhQ61KrMFCCkQBRoMMDU5MDAzNTQ2ODY1IgwcQGgU09b7uXVGoS4qkAVPr6aiNqttT9%2BSX86LFosUNGTlR1iDdkggyzgD6U6vg3Tybo9U1bcARQMF0pbE6z53BXCrdRJAVLBE%2FQedmS6kxdf1GWp26RaxSaohWPVJojUT5sGZb5QuoZCzTlirQYyUAbGfHtAS%2FFX7nvWAui%2Bu9JPf6p77BW%2FrUo36gRaPFLwlG2BNdZS%2F1YBpcnpcG1TnDKcdTeqOP7i%2Bpi62az0B%2FUfYO9e7tZG%2FG2lSQlBBkrMdU54%2Fu3cGvkK1Fzn%2BTN7lM7MGkXv8%2F10rgXbwNdHoEls9FibKn03saHHnMEr8i6ldLF8s39g9I0czjvHM5SG7vaHQxcoj3aP0ckOHQ9EhmQ0s%2BdJFXKv0dcZdsAK6xU4APf6lRhQd9FgbSQsKicvV3%2BiKkvcEWDLzSJfmeGfRmz5HSjWx91wRKo%2Fi0D4ySFvktU1yXtp0Nf2yMchA3lcM7Chscjv15Dt2s4xOsZFkisaDLNfvvmK07vpuDj9%2BHvLdm6AxiqLFWUoBTDoEYK4HjC5OogM5Kra8Qz8%2B0tQLt4fUTUIPx5Qz2YVIlr29%2BMQWSs0%2BAiN0WSZm5LLziYKWO8PaYvaQPMAKM8uebg%2Fm2l6rAdD9LI7wBRwC2F%2BdtWD07xGVwZGRHHDEIP6PuzL2FMN%2FKALrVMkLFMCjo6KMQgdJTuWF3XD1041FHs9qta266D5H1AsQT7rHD1ZINCvu7Rnj7rQLmwguIQCdHWBMSf4c32zaGMKpPbjP5O%2Fzz3dr%2FQqR6E9lWAuN7BR%2BfDqOx0UOz1WasS89sLDNMOFa2IsClCqExWEAI%2FLDA1BTyQFdduO9FEVQlsleAwgK%2FDTUjXnNAsSVMwYEp6%2FhZUX0ExYC2WFUMq8YkSTPwiBBrTC3h4DYBjqwAQVRsPvOZUDMxjG2d6s7xwAPBLhVG6tu%2FszfggaBzU8DDJtTFW0lAZ927XKHjHp23M8sBT31NY7MaQ67QB8u%2FQg3LlC9XhF7VCddmQ%2FbvwxYLX%2BVOc%2FTqr51ruIa63vbVMAF2ykghiO3FQuR%2BEusB88t8xAmfePNa7VZj5Z8QYMB84ZIqDeyZYe0qy%2BgWOV4lTNiZWeUi%2BQkPhaxeXvbTynlKqa6P1sH%2FcgVTMzhpoJ%2B&X-Amz-Algorithm=AWS4-HMAC-SHA256&X-Amz-Date=20261120T090931Z&X-Amz-SignedHeaders=host&X-Amz-Expires=299&X-Amz-Credential=ASIAQ3PHCVTYUGLUFN4B%2F20261120%2Fus-east-1%2Fs3%2Faws4_request&X-Amz-Signature=6e916864d8b1159c6c63fc3ebb8a998407a297afabd41d637d8c7bd968198145&hash=6379736fb09f44f35b8633b3cd73e709ed20baa4f35e1740ae802be854dde45d&host=68042c943591013ac2b2430a89b270f6af2c76d8dfd086a07176afe7c76c2c61&pii=B9780128211021000111&tid=spdf-cdaf5bd6-e7ef-4507-a189-664091600e76&sid=aaf8ccf21bf580497b88b7c0910f5d0ee35agxrqb&type=client&tsoh=d3d3LnNjaWVuY2VkaXJlY3QuY29t&rh=d3d3LnNjaWVuY2VkaXJlY3QuY29t&ua=1409065b0759565f095755&rr=a5d650f54fe65687&cc=no

clear; clc;

%% Geometri [m]
dh = 44.85e-3;    % hulldiameter i klemmen
d  = 45e-3;       % kabeldiameter
do = 50e-3;       % ytterdiameter klemme

a = 0;            % kabelen er massiv
b = d/2;          % nominell fugeradius
c = do/2;         % ytre radius klemme
delta = d - dh;   % total diametral interferens [m]

%% Ytre del: klemme, AISI 316L
Eo      = 193e9;  % [Pa]
muo     = 0.29;   % [-]
sigma_y = 170e6;  % flytegrense, min. ASTM A240 [Pa]

%% Indre del: kabel (effektiv verdi for hele tverrsnittet)
Ei  = 200e6;      % [Pa]  sett inn verdi fra kabeldatablad om tilgjengelig
mui = 0.45;       % [-]

%% Kontakttrykk, likn. 11.2
p = delta / (2*b*( (1/Eo)*((c^2+b^2)/(c^2-b^2) + muo) ...
                 + (1/Ei)*((b^2+a^2)/(b^2-a^2) - mui) ));   % [Pa]

%% Spenninger ved fugen, likn. 11.3 og 11.4
sigma_o =  p*(c^2+b^2)/(c^2-b^2);   % strekk i klemmen ved hullet [Pa]
sigma_i = -p*(b^2+a^2)/(b^2-a^2);   % trykk i kabelen [Pa], = -p naar a = 0

%% Aksiell holdekraft
L    = 40e-3;     % kontaktlengde (hoyde) [m]
mu_f = 0.3;       % friksjonskoeffisient staal mot kabelkappe (antatt)

A_k   = pi*d*L;            % kontaktflate [m^2]
F_max = mu_f*p*A_k;        % maks aksiell last for glidning [N]

w       = 49;              % kabelvekt i luft [N/m]
s       = 12;              % avstand mellom klemmer [m]
F_kabel = w*s;             % egenvekt kabel per klemme [N]
SF      = F_max/F_kabel;   % sikkerhetsfaktor mot glidning

%% Utskrift
fprintf('delta   = %.3f mm\n', delta*1e3)
fprintf('p       = %.2f MPa  (pressure-last i Abaqus)\n', p/1e6)
fprintf('sigma_o = %.2f MPa  (%.1f %% av flytegrensen)\n', sigma_o/1e6, 100*sigma_o/sigma_y)
fprintf('sigma_i = %.2f MPa\n', sigma_i/1e6)
fprintf('F_max   = %.0f N\n', F_max)
fprintf('F_kabel = %.0f N\n', F_kabel)
fprintf('SF      = %.1f\n', SF)

