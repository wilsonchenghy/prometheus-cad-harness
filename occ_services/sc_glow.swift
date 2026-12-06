// A glow round the SolidCraft window while the harness edits it live (scraft.Session(connect=...)): a cyan-to-violet
// gradient sweeping round the frame, sparks drifting off it. Click-through, follows the window, kept just above it (under
// whatever is in front of SolidCraft); exits when its stdin closes (the session ended or its process died). Built once by
// scraft._glow() with swiftc; macOS only.
import Cocoa

let pad: CGFloat = 14
let hues = [(0.20, 0.95, 1.00), (0.35, 0.45, 1.00), (0.62, 0.30, 1.00), (0.95, 0.35, 0.90), (0.20, 0.95, 1.00)]
    .map { NSColor(calibratedRed: $0.0, green: $0.1, blue: $0.2, alpha: 1).cgColor }

func ring(_ width: CGFloat, _ opacity: Float, _ blur: CGFloat) -> (CAGradientLayer, CAShapeLayer) {
    let g = CAGradientLayer()
    g.type = .conic
    g.colors = hues
    g.startPoint = CGPoint(x: 0.5, y: 0.5)
    g.opacity = opacity
    let m = CAShapeLayer()
    m.fillColor = nil
    m.strokeColor = NSColor.white.cgColor
    m.lineWidth = width
    if blur > 0 { m.shadowColor = NSColor.white.cgColor; m.shadowRadius = blur; m.shadowOpacity = 1; m.shadowOffset = .zero }
    g.mask = m
    return (g, m)
}

func appFrame() -> (NSRect, Int)? {
    guard let list = CGWindowListCopyWindowInfo([.optionOnScreenOnly, .excludeDesktopElements], kCGNullWindowID)
            as? [[String: Any]] else { return nil }
    var best: CGRect? = nil, num = 0
    for w in list where (w[kCGWindowOwnerName as String] as? String) == "SolidCraft"
                        && (w[kCGWindowLayer as String] as? Int) == 0 {
        if let b = w[kCGWindowBounds as String] as? NSDictionary, let r = CGRect(dictionaryRepresentation: b),
           r.width * r.height > (best.map { $0.width * $0.height } ?? 0) {
            best = r; num = w[kCGWindowNumber as String] as? Int ?? 0
        }
    }
    guard let r = best, let h = NSScreen.screens.first?.frame.height else { return nil }
    return (NSRect(x: r.minX - pad, y: h - r.maxY - pad, width: r.width + 2 * pad, height: r.height + 2 * pad), num)   // CG: top-left
}

let app = NSApplication.shared
app.setActivationPolicy(.accessory)
let win = NSWindow(contentRect: appFrame()?.0 ?? .zero, styleMask: .borderless, backing: .buffered, defer: false)
win.isOpaque = false
win.backgroundColor = .clear
win.ignoresMouseEvents = true
win.hasShadow = false
win.collectionBehavior = [.canJoinAllSpaces, .stationary, .ignoresCycle]
let view = NSView()
view.wantsLayer = true
win.contentView = view
let rings = [ring(8, 0.3, 6), ring(2, 1.0, 0)]                      // soft glow, crisp line
rings.forEach { view.layer!.addSublayer($0.0) }

// Sparks drifting off the frame: Core Animation's emitter (drawn by the window server on the GPU, no per-frame work
// here), a few dozen alive at a time.
func dot() -> CGImage {
    let s = 16, ctx = CGContext(data: nil, width: s, height: s, bitsPerComponent: 8, bytesPerRow: 0,
                                space: CGColorSpaceCreateDeviceRGB(), bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue)!
    let g = CGGradient(colorsSpace: nil, colors: [NSColor.white.cgColor, NSColor.white.withAlphaComponent(0).cgColor] as CFArray,
                       locations: [0, 1])!
    ctx.drawRadialGradient(g, startCenter: CGPoint(x: 8, y: 8), startRadius: 0, endCenter: CGPoint(x: 8, y: 8), endRadius: 8, options: [])
    return ctx.makeImage()!
}
let sparks = CAEmitterLayer()
sparks.emitterShape = .rectangle
sparks.emitterMode = .outline
sparks.renderMode = .additive
sparks.emitterCells = hues.dropLast().map { c in
    let e = CAEmitterCell()
    e.contents = dot()
    e.color = c
    e.birthRate = 9
    e.lifetime = 1.6
    e.lifetimeRange = 0.6
    e.velocity = 14
    e.velocityRange = 10
    e.emissionRange = .pi * 2
    e.scale = 0.28
    e.scaleRange = 0.15
    e.scaleSpeed = -0.12
    e.alphaSpeed = -0.6
    return e
}
view.layer!.addSublayer(sparks)

func layout() {
    let b = view.bounds
    let path = CGPath(roundedRect: b.insetBy(dx: pad - 4, dy: pad - 4), cornerWidth: 11, cornerHeight: 11, transform: nil)
    CATransaction.begin(); CATransaction.setDisableActions(true)
    for (g, m) in rings { g.frame = b; m.frame = b; m.path = path }
    sparks.frame = b
    sparks.emitterPosition = CGPoint(x: b.midX, y: b.midY)
    sparks.emitterSize = CGSize(width: b.width - 2 * (pad - 4), height: b.height - 2 * (pad - 4))
    CATransaction.commit()
}
layout()
var t: CGFloat = 0
Timer.scheduledTimer(withTimeInterval: 1.0 / 30, repeats: true) { _ in
    t += 1.0 / 30
    if let (f, num) = appFrame() {                                      // just above SolidCraft's window: under
        if f != win.frame { win.setFrame(f, display: false); layout() }  // anything in front of it
        win.order(.above, relativeTo: num)
    } else { win.orderOut(nil); return }
    let a = t * 1.6                                                     // the sweep: one turn in ~4 s
    let breathe = Float(0.75 + 0.25 * sin(t * 2.2))
    CATransaction.begin(); CATransaction.setDisableActions(true)
    for (i, (g, _)) in rings.enumerated() {
        g.endPoint = CGPoint(x: 0.5 + 0.5 * cos(a), y: 0.5 + 0.5 * sin(a))
        if i == 0 { g.opacity = 0.3 * breathe }
    }
    CATransaction.commit()
}
DispatchQueue.global().async { while readLine() != nil {}; exit(0) }   // stdin closed: the session is over
app.run()
