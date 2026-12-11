#pragma once

#include "CoreMinimal.h"
#include "Modules/ModuleManager.h"

DECLARE_LOG_CATEGORY_EXTERN(LogAutoTrains, Log, All);

// Auto Trains' own log, Saved/Logs/AutoTrains/AutoTrains.log, rolled at 64 MB into AutoTrains-1.log to -3.log and written
// on a worker. Every line goes there in full; Display, Warning and Error lines also go to the game's log, first line only.
namespace ATLog
{
	// Opens the file (the last session's becomes AutoTrains-1.log); Stop closes it.
	void Start();
	void Stop();
	void Write(ELogVerbosity::Type Verbosity, const FString& Text);
}

// UE_LOG for Auto Trains: the line is built only when LogAutoTrains lets that verbosity through.
#define AT_LOG(Verbosity, Format, ...) \
	do \
	{ \
		if (!LogAutoTrains.IsSuppressed(ELogVerbosity::Verbosity)) \
		{ \
			ATLog::Write(ELogVerbosity::Verbosity, FString::Printf(Format, ##__VA_ARGS__)); \
		} \
	} while (false)

class AFGTrain;

// A train's name for the log. Trains sharing a name (every train nobody named is "Train") get the end of their actor's
// name, which the save keeps, so log lines tell them apart; SmartTrains names them the same way.
FString ATTrainName(const AFGTrain* Train);

// Module entry point for Auto Trains.
class FAutoTrainsModule : public IModuleInterface
{
public:
	virtual void StartupModule() override;
	virtual void ShutdownModule() override;
};
