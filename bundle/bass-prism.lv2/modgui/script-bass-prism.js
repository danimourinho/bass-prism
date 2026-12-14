function (event, funcs) {
    var data = event.data;
    var syms = ['feed', 'lowmute', 'midmute', 'highmute', 'cabon', 'cablow'];
    function find(sym) {
        if (sym == 'feed') return event.icon.find('[bp-feed]');
        if (sym == 'cabon' || sym == 'cablow') return event.icon.find('[bp-tog="' + sym + '"]');
        return event.icon.find('[bp-mute="' + sym + '"]');
    }
    function draw(sym) {
        find(sym).toggleClass('on', data.vals[sym] > 0.5);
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
        data.vals = { feed: 0, lowmute: 0, midmute: 0, highmute: 0, cabon: 1, cablow: 0 };
        data.lastTouch = 0;
        var p = event.ports;
        if (p && p.length) {
            for (var i = 0; i < p.length; i++) {
                if (data.vals.hasOwnProperty(p[i].symbol)) { data.vals[p[i].symbol] = p[i].value; }
            }
        }
        for (var j = 0; j < syms.length; j++) { draw(syms[j]); bind(syms[j]); }
        // IR SELECT looks pushed in while held down
        var ir = event.icon.find('.bp-irsel');
        ir.on('mousedown touchstart', function () { jQuery(this).addClass('bp-down'); });
        ir.on('mouseup mouseleave touchend touchcancel', function () { jQuery(this).removeClass('bp-down'); });
    } else if (event.type == 'change' && data.vals && data.vals.hasOwnProperty(event.symbol)) {
        data.vals[event.symbol] = event.value;
        draw(event.symbol);
    }
}
