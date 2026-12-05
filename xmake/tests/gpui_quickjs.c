/* Socket-free C11 consumer of the exact GPUI QuickJS static library. */
#include "quickjs.h"

#include <stdio.h>
#include <string.h>

int main(void) {
    JSRuntime *runtime = JS_NewRuntime();
    if (!runtime) {
        return 1;
    }
    JSContext *context = JS_NewContext(runtime);
    if (!context) {
        JS_FreeRuntime(runtime);
        return 1;
    }
    const char *expression = "21 * 2";
    JSValue value = JS_Eval(context, expression, strlen(expression), "gpui-quickjs-smoke", JS_EVAL_TYPE_GLOBAL);
    int32_t number = 0;
    int failed = JS_IsException(value) || JS_ToInt32(context, &number, value) != 0 || number != 42;
    JS_FreeValue(context, value);
    JS_FreeContext(context);
    JS_FreeRuntime(runtime);
    if (failed) {
        fprintf(stderr, "GPUI_QUICKJS_SMOKE FAIL\n");
        return 1;
    }
    printf("GPUI_QUICKJS_SMOKE PASS: expression returned 42\n");
    return 0;
}
