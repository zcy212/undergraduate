function M = read_spreadsheet(filepath)
% read_spreadsheet  读取 .xlsx/.xls 或文本表格（CSV/制表符分隔）。
%   先按 Excel 工作簿读；若失败（如 .xls 实为文本或格式不兼容），再按文本表格读。
%   M = read_spreadsheet(filepath)
try
    M = readmatrix(filepath);
catch e1
    try
        % 部分 .xls 实为 CSV/制表符等，按文本读
        M = readmatrix(filepath, 'FileType', 'text');
    catch
        try
            T = readtable(filepath, 'FileType', 'text', 'VariableNamingRule', 'preserve');
            M = table2array(T);
        catch e3
            rethrow(e1);
        end
    end
end
end
