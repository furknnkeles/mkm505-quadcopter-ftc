function beautify_fig(fig)
%BEAUTIFY_FIG  Kaydetmeden once figuru rapor/sunum icin okunur hale getirir:
%   tuvali kucultur (yazi/cizgi oransal buyur), cizgileri kalinlastirir,
%   lejantlari kompaktlastirir.
for h = [findall(fig, 'Type', 'line')' findall(fig, 'Type', 'stair')' findall(fig, 'Type', 'errorbar')']
    h.LineWidth = max(1.8, 1.3*h.LineWidth);
end
for h = findall(fig, 'Type', 'constantline')'
    h.LineWidth = max(1.8, 1.4*h.LineWidth); h.FontSize = 10;
end
for t = findall(fig, 'Type', 'text')'
    t.FontSize = max(10, t.FontSize);
end
for ax = findall(fig, 'Type', 'axes')'
    ax.FontSize = 12; ax.LineWidth = 1.1;
    ax.Title.FontSize = 13; ax.XLabel.FontSize = 12; ax.YLabel.FontSize = 12;
end
for lg = findall(fig, 'Type', 'legend')'
    lg.FontSize = 10; lg.ItemTokenSize = [24 10];
    n = numel(lg.String);
    if n > 3 && ~contains(lg.Location, 'outside')
        lg.NumColumns = ceil(n/2);
    end
end
for tl = findall(fig, 'Type', 'tiledlayout')'
    tl.Title.FontSize = 14;
end
end
