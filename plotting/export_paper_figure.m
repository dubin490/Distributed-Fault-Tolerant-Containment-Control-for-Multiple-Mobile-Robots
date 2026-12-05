function export_paper_figure(fig, outputFolder, stem)
%EXPORT_PAPER_FIGURE Save only the vector PDF used by the manuscript.
arguments
    fig (1,1) matlab.ui.Figure
    outputFolder (1,1) string
    stem (1,1) string
end
drawnow;
exportgraphics(fig, fullfile(outputFolder, stem + '.pdf'), 'ContentType', 'vector', 'BackgroundColor', 'white');
fprintf('Exported %s\n', stem);
end
