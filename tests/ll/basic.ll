; Smoke test for the DSC backend: llc -mtriple=dsc basic.ll -o basic.s
target triple = "dsc"

@counter = global i16 5
@bytes = global [4 x i8] c"abc\00"
@lng = global i32 100000
@ptr = global ptr @counter

define i16 @add16(i16 %a, i16 %b) {
  %r = add i16 %a, %b
  ret i16 %r
}

define i16 @arith(i16 %a, i16 %b, i16 %c) {
  %x = sub i16 %a, %b
  %y = and i16 %x, %c
  %z = or i16 %y, 256
  %w = xor i16 %z, 3
  %s = shl i16 %w, 2
  %t = ashr i16 %s, 1
  %u = lshr i16 %t, %c
  ret i16 %u
}

define i32 @add32(i32 %a, i32 %b) {
  %r = add i32 %a, %b
  ret i32 %r
}

define i32 @widen(i16 %a, i16 %b) {
  %x = sext i16 %a to i32
  %y = zext i16 %b to i32
  %r = add i32 %x, %y
  ret i32 %r
}

define i16 @narrow(i32 %a) {
  %r = trunc i32 %a to i16
  ret i16 %r
}

define i16 @load_global() {
  %v = load i16, ptr @counter
  %w = add i16 %v, 1
  store i16 %w, ptr @counter
  ret i16 %w
}

define i16 @load_byte_global(i16 %i) {
  %b = load i8, ptr getelementptr (i8, ptr @bytes, i32 1)
  %r = zext i8 %b to i16
  ret i16 %r
}

define i16 @deref(ptr %p) {
  %q = getelementptr i16, ptr %p, i32 3
  %v = load i16, ptr %q
  ret i16 %v
}

define void @store_byte(ptr %p, i16 %v) {
  %t = trunc i16 %v to i8
  %q = getelementptr i8, ptr %p, i32 5
  store i8 %t, ptr %q
  ret void
}

define ptr @get_ptr() {
  ret ptr @bytes
}

define i32 @load_long(ptr %p) {
  %v = load i32, ptr %p
  ret i32 %v
}

define i16 @max(i16 %a, i16 %b) {
  %c = icmp sgt i16 %a, %b
  %r = select i1 %c, i16 %a, i16 %b
  ret i16 %r
}

define i16 @umin32(i32 %a, i32 %b) {
  %c = icmp ult i32 %a, %b
  %r = select i1 %c, i16 1, i16 2
  ret i16 %r
}

define i16 @sum(ptr %p, i16 %n) {
entry:
  br label %loop
loop:
  %i = phi i16 [0, %entry], [%i1, %loop]
  %acc = phi i16 [0, %entry], [%acc1, %loop]
  %q = getelementptr i16, ptr %p, i16 %i
  %v = load i16, ptr %q
  %acc1 = add i16 %acc, %v
  %i1 = add i16 %i, 1
  %done = icmp eq i16 %i1, %n
  br i1 %done, label %exit, label %loop
exit:
  ret i16 %acc1
}

declare i16 @ext(i16, i16)

define i16 @caller(i16 %a) {
  %x = call i16 @ext(i16 %a, i16 7)
  %y = add i16 %x, %a
  ret i16 %y
}

define i16 @locals(i16 %a) {
  %buf = alloca [4 x i16]
  %p = getelementptr [4 x i16], ptr %buf, i32 0, i32 2
  store volatile i16 %a, ptr %p
  %v = load volatile i16, ptr %p
  %c = call i16 @ext(i16 %v, i16 0)
  ret i16 %c
}

define i16 @mul(i16 %a, i16 %b) {
  %r = mul i16 %a, %b
  ret i16 %r
}

define void @mmio() {
  store volatile i16 1, ptr inttoptr (i32 114944 to ptr)
  ret void
}
