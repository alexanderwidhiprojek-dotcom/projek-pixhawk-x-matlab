function report = verify_code_freeze_matlab(folder_path)
% VERIFY_CODE_FREEZE_MATLAB  Menghitung SHA-256 file Starter Template langsung di MATLAB.
%   Menggunakan java.security.MessageDigest (bawaan JVM MATLAB R2025b+, tanpa toolbox tambahan).

    if nargin < 1 || isempty(folder_path)
        folder_path = pwd;
    end

    files = { ...
        'lock_safety_envelope.m', ...
        'lock_mavlink_interface.m', ...
        'run_competition_flight.m', ...
        'config_competition_params.m', ...
        'student_mission_controller.m'};

    fprintf('================ SHA-256 AUDIT REPORT ================\n');
    report = struct();
    for i = 1:numel(files)
        fpath = fullfile(folder_path, files{i});
        if ~exist(fpath, 'file')
            error('File wajib tidak ditemukan: %s', fpath);
        end
        raw_txt = fileread(fpath);
        norm_txt = strrep(raw_txt, sprintf('\r\n'), sprintf('\n'));
        h_hex = compute_sha256_str(norm_txt);
        field_key = regexprep(files{i}, '\.m$', '');
        report.(field_key) = h_hex;
        fprintf(' %-32s : %s (Short: %s)\n', files{i}, h_hex, upper(h_hex(1:8)));
    end
    fprintf('======================================================\n');
end

function hex_str = compute_sha256_str(str_in)
    md = java.security.MessageDigest.getInstance('SHA-256');
    md.update(uint8(unicode2native(str_in, 'UTF-8')));
    digest_bytes = typecast(md.digest(), 'uint8');
    hex_str = lower(reshape(dec2hex(digest_bytes, 2)', 1, []));
end
