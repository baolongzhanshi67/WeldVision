#pragma once
#include <QString>
#include <QtGlobal>

namespace robot {
bool validAddress(const QString &address);
QString statusText(quint32 bits);
QString sdkProblem(int code);
QString missingRuntime();
int runReader();
}
