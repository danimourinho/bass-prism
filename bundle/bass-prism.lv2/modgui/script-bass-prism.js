function (event, funcs) {
    var data = event.data;
    var el = event.icon.find('[bp-feed]');
    function draw(v) {
        if (v > 0.5) { el.addClass('on'); el.removeClass('off'); }
        else { el.removeClass('on'); el.addClass('off'); }
    }
    if (event.type == 'start') {
        data.feed = 0;
        data.lastTouch = 0;
        var p = event.ports;
        if (p && p.length) {
            for (var i = 0; i < p.length; i++) {
                if (p[i].symbol == 'feed') { data.feed = p[i].value; }
            }
        }
        draw(data.feed);
        var flip = function (e) {
            e.preventDefault();
            data.feed = data.feed > 0.5 ? 0 : 1;
            funcs.set_port_value('feed', data.feed);
            draw(data.feed);
        };
        el.on('touchstart', function (e) { data.lastTouch = Date.now(); flip(e); });
        el.on('mousedown', function (e) {
            if (Date.now() - data.lastTouch < 1000) { e.preventDefault(); return; }
            flip(e);
        });
    } else if (event.type == 'change' && event.symbol == 'feed') {
        data.feed = event.value;
        draw(data.feed);
    }
}
