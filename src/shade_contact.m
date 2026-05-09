function shade_contact(ax, contact_signal, time, color, alpha, phase)
    % phase: 'stance' (default) shade when contact>0.5; 'swing' shade when contact<=0.5
    if nargin < 4, color = 'green'; end
    if nargin < 5, alpha = 0.15; end
    if nargin < 6, phase = 'stance'; end
    if strcmpi(phase, 'swing')
        contact_bin = double(contact_signal <= 0.5);
    else
        contact_bin = double(contact_signal > 0.5);
    end
    in_contact = false;
    t_start = 0;
    hold(ax, 'on');
    for k = 1:length(contact_bin)
        if contact_bin(k) == 1 && ~in_contact
            in_contact = true;
            t_start = time(k);
        elseif contact_bin(k) == 0 && in_contact
            in_contact = false;
            area = fill(ax, [t_start, time(k), time(k), t_start], [ax.YLim(1), ax.YLim(1), ax.YLim(2), ax.YLim(2)], ...
                 color, 'FaceAlpha', alpha, 'EdgeColor', 'none', 'HandleVisibility', 'off');
            uistack(area, 'bottom');
        end
    end
    if in_contact
        area = fill(ax, [t_start, time(end), time(end), t_start], [ax.YLim(1), ax.YLim(1), ax.YLim(2), ax.YLim(2)], ...
             color, 'FaceAlpha', alpha, 'EdgeColor', 'none', 'HandleVisibility', 'off');
        uistack(area, 'bottom');
    end
    hold(ax, 'off');
end
