function style_paper_axes(ax, config)
%STYLE_PAPER_AXES Style an explicit axes handle; never changes global defaults.
arguments
    ax (1,1) matlab.graphics.axis.Axes
    config (1,1) struct
end
set(ax, 'FontName', config.fontName, 'FontSize', config.fontSize, ...
    'LineWidth', 0.6, 'Box', 'on', 'TickDir', 'out', 'GridAlpha', 0.12);
grid(ax, 'on');
set(ax, 'XMinorGrid', 'off', 'YMinorGrid', 'off');
end
