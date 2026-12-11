function (event, funcs) {
    var data = event.data;
    var syms = ['feed', 'lowmute', 'midmute', 'highmute'];
    function find(sym) {
        return sym == 'feed' ? event.icon.find('[bp-feed]') : event.icon.find('[bp-mute="' + sym + '"]');
    }
    function draw(sym) {
        var el = find(sym);
        if (data.vals[sym] > 0.5) { el.addClass('on'); el.removeClass('off'); }
        else { el.removeClass('on'); el.addClass('off'); }
    }
    function bind(sym) {
        var el = find(sym);
        var flip = function (e) {
            e.preventDefault();
            data.vals[sym] = data.vals[sym] > 0.5 ? 0 : 1;
            funcs.set_port_value(sym, data.vals[sym]);
            draw(sym);
        };
        el.on('touchstart', function (e) { data.lastTouch = Date.now(); flip(e); });
        el.on('mousedown', function (e) {
            if (Date.now() - data.lastTouch < 1000) { e.preventDefault(); return; }
            flip(e);
        });
    }
    if (event.type == 'start') {
        data.vals = { feed: 0, lowmute: 0, midmute: 0, highmute: 0 };
        data.lastTouch = 0;
        var p = event.ports;
        if (p && p.length) {
            for (var i = 0; i < p.length; i++) {
                if (data.vals.hasOwnProperty(p[i].symbol)) { data.vals[p[i].symbol] = p[i].value; }
            }
        }
        for (var j = 0; j < syms.length; j++) { draw(syms[j]); bind(syms[j]); }
    } else if (event.type == 'change' && data.vals && data.vals.hasOwnProperty(event.symbol)) {
        data.vals[event.symbol] = event.value;
        draw(event.symbol);
    }
}
