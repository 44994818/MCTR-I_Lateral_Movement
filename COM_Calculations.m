% Top views in Fusion assembly coordinates. Update the CAD inputs as needed.
mass = [5.90; 4.44; 4.85; 4.80; 0.23; 0.80; 0.56];
xy = [203.508 231.241; 257.569 229.176; 386.998 -43.473; ...
      205 230; 262.314 438.725; 32 237; 104.605 444.379];
target = [205 230];
mCounter = 4.96;
moment = mass.' * xy;
before = moment / sum(mass);
total = sum(mass) + mCounter;
counter = (total * target - moment) / mCounter;
after = (moment + mCounter * counter) / total;

fprintf('Before COM: (%.2f, %.2f) mm\n', before);
fprintf('Counterweight centre: (%.2f, %.2f) mm\n', counter);
fprintf('After COM: (%.2f, %.2f) mm\n', after);

for stage = 1:2
    fig = figure('Color','w','Position',[100 100 740 680]);
    hold on; grid on; axis equal;
    rectangle('Position',[0 0 410 460],'EdgeColor',[.35 .43 .50], ...
              'LineWidth',1.6);
    motor = scatter(xy(3,1),xy(3,2),65,[.75 .32 .14],'filled');
    old = scatter(before(1),before(2),75,[.42 .46 .51],'filled');
    if stage == 1
        goal = scatter(target(1),target(2),100,[.08 .38 .70],'+','LineWidth',2);
        legend([motor old goal],{'3-phase motor','COM before','Spool target'}, ...
               'Location','southoutside','Orientation','horizontal');
        title('Trolley COM before counterweight');
        name = 'Trolley_COM_Before.png';
    else
        block = scatter(counter(1),counter(2),75,[.10 .52 .33],'filled');
        shift = after - before;
        quiver(before(1),before(2),shift(1),shift(2),0, ...
               'Color',[.08 .38 .70],'LineWidth',1.7);
        new = scatter(after(1),after(2),80,[.08 .38 .70],'filled');
        legend([motor old new block],{'3-phase motor', ...
                'COM before', ...
               'COM after','Ideal counterweight centre'}, ...
               'Location','southoutside','Orientation','horizontal');
        title('Calculated COM with ideal counterweight placement');
        name = 'Trolley_COM_After.png';
    end
    subtitle('Provisional calculation');
    xlabel('Fusion X (mm)'); ylabel('Fusion Y (mm)');
    xlim([-40 450]); ylim([-80 510]);
    exportgraphics(fig,name,'Resolution',300);
end
