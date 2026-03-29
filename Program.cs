using Raylib_cs;
using System.Numerics;

var rng = new Random();
var shapes = new List<Shape>();
var btn = new Rectangle(10, 10, 160, 40);

Shape ? dragged = null;
Vector2 dragOffset = Vector2.Zero;
Vector2 prevMouse = Vector2.Zero;
Vector2 mouseVel = Vector2.Zero;

Raylib.InitWindow(Phys.W, Phys.H, "Physics Engine");
Raylib.SetTargetFPS(60);

while (!Raylib.WindowShouldClose())
{
    float dt = Raylib.GetFrameTime();
    var mouse = Raylib.GetMousePosition();
    mouseVel = dt > 0 ? (mouse - prevMouse) / dt : Vector2.Zero;
    prevMouse = mouse;

    // Pick up shape on click (skip if clicking button)
    if (Raylib.IsMouseButtonPressed(MouseButton.Left))
    {
        if (Raylib.CheckCollisionPointRec(mouse, btn))
        {
            float x = rng.NextSingle() * (Phys.W - 100) + 50;
            if (rng.Next(2) == 0)
                shapes.Add(new Ball(x, 50, rng.NextSingle() * 20 + 10, rng));
            else
                shapes.Add(new Box(x, 50, rng.NextSingle() * 40 + 20, rng.NextSingle() * 40 + 20, rng));
        }
        else
        {
            // Pick topmost shape under cursor
            for (int i = shapes.Count - 1; i >= 0; i--)
            {
                if (shapes[i].Contains(mouse))
                {
                    dragged = shapes[i];
                    dragOffset = shapes[i].Pos - mouse;
                    dragged.Vel = Vector2.Zero;
                    dragged.AngVel = 0;
                    break;
                }
            }
        }
    }

    // Drag
    if (dragged != null && Raylib.IsMouseButtonDown(MouseButton.Left))
    {
        dragged.Pos = mouse + dragOffset;
        dragged.Vel = Vector2.Zero;
        dragged.AngVel = 0;
    }

    // Fling on release
    if (Raylib.IsMouseButtonReleased(MouseButton.Left) && dragged != null)
    {
        dragged.Vel = mouseVel;
        dragged = null;
    }

    foreach (var s in shapes)
        if (s != dragged) s.Update(dt);

    for (int i = 0; i < shapes.Count; i++)
        for (int j = i + 1; j < shapes.Count; j++)
            if ((shapes[i] != dragged && shapes[j] != dragged) || (shapes[i] == dragged && shapes[j] == dragged) || (shapes[i] == dragged && shapes[j] != dragged) || (shapes[i] != dragged && shapes[j] == dragged))
                Collide(shapes[i], shapes[j]);

    Raylib.BeginDrawing();
    Raylib.ClearBackground(Color.Black);
    foreach (var s in shapes) s.Draw();

    bool hover = Raylib.CheckCollisionPointRec(mouse, btn);
    Raylib.DrawRectangleRec(btn, hover ? Color.DarkGray : Color.Gray);
    Raylib.DrawRectangleLinesEx(btn, 2, Color.White);
    Raylib.DrawText("Spawn Shape", 22, 22, 20, Color.White);
    Raylib.DrawText($"Shapes: {shapes.Count}", 10, 60, 18, Color.LightGray);
    Raylib.EndDrawing();
}

Raylib.CloseWindow();

//Local helpers

static float Cross(Vector2 a, Vector2 b) => a.X * b.Y - a.Y * b.X;

static void ApplyImpulse(Shape a, Shape b, Vector2 n, float depth, Vector2 contact)
{
    a.Pos -= n * (depth / 2);
    b.Pos += n * (depth / 2);

    Vector2 ra = contact - a.Pos;
    Vector2 rb = contact - b.Pos;

    // Velocity at contact point including angular contribution
    Vector2 vA = a.Vel + new Vector2(-a.AngVel * ra.Y, a.AngVel * ra.X);
    Vector2 vB = b.Vel + new Vector2(-b.AngVel * rb.Y, b.AngVel * rb.X);

    float relVel = Vector2.Dot(vB - vA, n);
    if (relVel > 0) return;

    float raCn = Cross(ra, n);
    float rbCn = Cross(rb, n);
    float denom = 2f + raCn * raCn * a.InvI + rbCn * rbCn * b.InvI;
    float j = -(1 + Phys.Restitution) * relVel / denom;

    Vector2 imp = n * j;
    a.Vel -= imp;
    b.Vel += imp;
    // Torque from impulse (angular impulse = r x F / I)
    a.AngVel -= Cross(ra, imp) * a.InvI;
    b.AngVel += Cross(rb, imp) * b.InvI;
}

static void Collide(Shape a, Shape b)
{
    if (a is Ball ba && b is Ball bb) CollideBalls(ba, bb);
    else if (a is Box xa && b is Box xb) CollideBoxes(xa, xb);
    else if (a is Ball bc && b is Box bx) CollideBallBox(bc, bx);
    else if (a is Box bx2 && b is Ball bc2) CollideBallBox(bc2, bx2);
}

static void CollideBalls(Ball a, Ball b)
{
    Vector2 d = b.Pos - a.Pos;
    float dist = d.Length();
    float minD = a.R + b.R;
    if (dist >= minD || dist == 0) return;
    Vector2 n = d / dist;
    ApplyImpulse(a, b, n, minD - dist, a.Pos + n * a.R);
}

static void CollideBoxes(Box a, Box b)
{
    if (!SATBoxBox(a, b, out var n, out float depth)) return;
    Vector2 contact = (a.Pos + b.Pos) / 2f;
    ApplyImpulse(a, b, n, depth, contact);
}

static bool SATBoxBox(Box a, Box b, out Vector2 normal, out float depth)
{
    normal = Vector2.Zero;
    depth = float.MaxValue;

    Vector2[] axes =
    [
        new( MathF.Cos(a.Angle),  MathF.Sin(a.Angle)),
        new(-MathF.Sin(a.Angle),  MathF.Cos(a.Angle)),
        new( MathF.Cos(b.Angle),  MathF.Sin(b.Angle)),
        new(-MathF.Sin(b.Angle),  MathF.Cos(b.Angle)),
    ];

    var aV = a.Vertices();
    var bV = b.Vertices();

    foreach (var ax in axes)
    {
        float aMin = float.MaxValue, aMax = float.MinValue;
        float bMin = float.MaxValue, bMax = float.MinValue;
        foreach (var v in aV) { float p = Vector2.Dot(v, ax); if (p < aMin) aMin = p; if (p > aMax) aMax = p; }
        foreach (var v in bV) { float p = Vector2.Dot(v, ax); if (p < bMin) bMin = p; if (p > bMax) bMax = p; }
        float overlap = MathF.Min(aMax, bMax) - MathF.Max(aMin, bMin);
        if (overlap <= 0) return false;
        if (overlap < depth) { depth = overlap; normal = ax; }
    }

    if (Vector2.Dot(b.Pos - a.Pos, normal) < 0) normal = -normal;
    return true;
}

static void CollideBallBox(Ball c, Box b)
{
    // Rotate circle center into box local space
    float cosA = MathF.Cos(-b.Angle), sinA = MathF.Sin(-b.Angle);
    Vector2 d = c.Pos - b.Pos;
    Vector2 local = new(d.X * cosA - d.Y * sinA, d.X * sinA + d.Y * cosA);

    float hw = b.W / 2, hh = b.H / 2;
    Vector2 closest = new(Math.Clamp(local.X, -hw, hw), Math.Clamp(local.Y, -hh, hh));
    Vector2 ld = local - closest;
    float dist = ld.Length();
    if (dist >= c.R) return;

    // Rotate normal back to world space
    Vector2 ln = dist == 0 ? new Vector2(1, 0) : ld / dist;
    float cosB = MathF.Cos(b.Angle), sinB = MathF.Sin(b.Angle);
    Vector2 n = new(ln.X * cosB - ln.Y * sinB, ln.X * sinB + ln.Y * cosB);
    Vector2 contact = c.Pos - n * c.R;
    ApplyImpulse(b, c, n, c.R - dist, contact); // n points box to circle, so box is 'a' and circle is 'b'
}

static class Phys
{
    public const int W = 800, H = 600;
    public const float Gravity = 500f;
    public const float Restitution = 0.25f;
    public const float FloorFriction = 0.80f;
    public const float AngDamping = 0.995f;
    public const float Rad2Deg = 180f / MathF.PI;
}


//Shape classes
abstract class Shape
{
    public Vector2 Pos, Vel;
    public Color Color;
    public float AngVel;
    public virtual float InvI => 0f;

    protected Shape(float x, float y, Random rng)
    {
        Pos = new(x, y);
        Vel = new(rng.NextSingle() * 200 - 100, 0);
        Color = new((byte)rng.Next(100, 255), (byte)rng.Next(100, 255), (byte)rng.Next(100, 255), (byte)255);
    }

    public abstract void Update(float dt);
    public abstract void Draw();
    public abstract bool Contains(Vector2 point);
}

class Ball : Shape
{
    public float R;

    public Ball(float x, float y, float r, Random rng) : base(x, y, rng) => R = r;

    public override void Update(float dt)
    {
        Vel.Y += Phys.Gravity * dt;
        Pos += Vel * dt;

        if (Pos.X - R < 0)      { Pos.X = R;           Vel.X =  MathF.Abs(Vel.X) * Phys.Restitution; }
        if (Pos.X + R > Phys.W) { Pos.X = Phys.W - R;  Vel.X = -MathF.Abs(Vel.X) * Phys.Restitution; }
        if (Pos.Y - R < 0)      { Pos.Y = R;           Vel.Y =  MathF.Abs(Vel.Y) * Phys.Restitution; }
        if (Pos.Y + R > Phys.H) { Pos.Y = Phys.H - R;  Vel.Y = -MathF.Abs(Vel.Y) * Phys.Restitution; Vel.X *= Phys.FloorFriction; }
    }

    public override void Draw() => Raylib.DrawCircleV(Pos, R, Color);
    public override bool Contains(Vector2 p) => Vector2.Distance(p, Pos) <= R;
}

class Box : Shape
{
    public float W, H, Angle;
    private readonly float invI;
    public override float InvI => invI;

    public Box(float x, float y, float w, float h, Random rng) : base(x, y, rng)
    {
        W = w; H = h;
        Angle = rng.NextSingle() * MathF.Tau;
        AngVel = (rng.NextSingle() - 0.5f) * 6f;
        // Moment of inertia for a rectangle 12  (unit mass)
        invI = 12f / (W * W + H * H);
    }

    public override void Update(float dt)
    {
        Vel.Y += Phys.Gravity * dt;
        Pos += Vel * dt;
        Angle += AngVel * dt;
        AngVel *= Phys.AngDamping;

        // AABB extents of the rotated box: |hw*cos| + |hh*sin|
        float hw = W / 2, hh = H / 2;
        float ac = MathF.Abs(MathF.Cos(Angle)), as_ = MathF.Abs(MathF.Sin(Angle));
        float extX = hw * ac + hh * as_;
        float extY = hw * as_ + hh * ac;

        if (Pos.X - extX < 0)       { Pos.X = extX;           Vel.X =  MathF.Abs(Vel.X) * Phys.Restitution; AngVel *= -Phys.Restitution; }
        if (Pos.X + extX > Phys.W)  { Pos.X = Phys.W - extX;  Vel.X = -MathF.Abs(Vel.X) * Phys.Restitution; AngVel *= -Phys.Restitution; }
        if (Pos.Y - extY < 0)       { Pos.Y = extY;           Vel.Y =  MathF.Abs(Vel.Y) * Phys.Restitution; }
        if (Pos.Y + extY > Phys.H)  { Pos.Y = Phys.H - extY;  Vel.Y = -MathF.Abs(Vel.Y) * Phys.Restitution; Vel.X *= Phys.FloorFriction; AngVel *= Phys.FloorFriction; }
    }

    public Vector2[] Vertices()
    {
        float hw = W / 2, hh = H / 2;
        float c = MathF.Cos(Angle), s = MathF.Sin(Angle);
        // Scaled axes of the box
        Vector2 rx = new(c * hw,  s * hw);
        Vector2 ry = new(-s * hh, c * hh);
        return [Pos - rx - ry, Pos + rx - ry, Pos + rx + ry, Pos - rx + ry];
    }

    public override void Draw()
    {
        Raylib.DrawRectanglePro(
            new Rectangle(Pos.X, Pos.Y, W, H),
            new Vector2(W / 2, H / 2),
            Angle * Phys.Rad2Deg,
            Color);
    }

    public override bool Contains(Vector2 p)
    {
        // Transform point into box space
        Vector2 d = p - Pos;
        float c = MathF.Cos(-Angle), s = MathF.Sin(-Angle);
        Vector2 local = new(d.X * c - d.Y * s, d.X * s + d.Y * c);
        return MathF.Abs(local.X) <= W / 2 && MathF.Abs(local.Y) <= H / 2;
    }
}
