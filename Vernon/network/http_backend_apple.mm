#include "network/http_backend.h"

#ifdef __APPLE__

#import <Foundation/Foundation.h>

#include <cstring>
#include <string>

namespace vernon::net::detail {

void startAsyncHttpRequest(const HttpRequest &request, const ParsedUrl &, std::shared_ptr<CancelToken> cancel,
                           std::function<void(HttpResponse)> deliver) {
    if (cancel->isCancelled()) {
        HttpResponse response;
        response.error = "request cancelled";
        deliver(std::move(response));
        return;
    }

    @autoreleasepool {
        NSString *urlString = [NSString stringWithUTF8String:request.url.c_str()];
        NSURL *nsUrl = urlString ? [NSURL URLWithString:urlString] : nil;
        if (!nsUrl) {
            HttpResponse response;
            response.error = "invalid URL: " + request.url;
            deliver(std::move(response));
            return;
        }

        NSMutableURLRequest *nsRequest = [NSMutableURLRequest requestWithURL:nsUrl];
        nsRequest.HTTPMethod = [NSString stringWithUTF8String:request.method.c_str()];
        if (request.timeout_s > 0.0F) {
            nsRequest.timeoutInterval = static_cast<NSTimeInterval>(request.timeout_s);
        }

        for (const auto &[key, value] : request.headers) {
            NSString *k = [NSString stringWithUTF8String:key.c_str()];
            NSString *v = [NSString stringWithUTF8String:value.c_str()];
            if (k && v) {
                [nsRequest setValue:v forHTTPHeaderField:k];
            }
        }

        if (!request.body.empty()) {
            nsRequest.HTTPBody = [NSData dataWithBytes:request.body.data() length:request.body.size()];
        }

        auto deliver_fn = std::make_shared<std::function<void(HttpResponse)>>(std::move(deliver));
        NSURLSessionDataTask *task = [[NSURLSession sharedSession]
            dataTaskWithRequest:nsRequest
              completionHandler:^(NSData *data, NSURLResponse *urlResponse, NSError *error) {
                  cancel->clearAbort();
                  HttpResponse out;
                  if (error != nil) {
                      const char *desc = error.localizedDescription ? error.localizedDescription.UTF8String : "request failed";
                      out.error = desc ? std::string(desc) : std::string("request failed");
                  } else if ([urlResponse isKindOfClass:[NSHTTPURLResponse class]]) {
                      NSHTTPURLResponse *httpResp = (NSHTTPURLResponse *)urlResponse;
                      out.status_code = static_cast<i32>(httpResp.statusCode);
                      NSDictionary *allHeaders = httpResp.allHeaderFields;
                      for (id headerKey in allHeaders) {
                          NSString *kStr = [headerKey description];
                          NSString *vStr = [allHeaders[headerKey] description];
                          if (kStr.UTF8String && vStr.UTF8String) {
                              out.headers.emplace_back(kStr.UTF8String, vStr.UTF8String);
                          }
                      }
                      if (data != nil && data.length > 0) {
                          out.body.resize(data.length);
                          std::memcpy(out.body.data(), data.bytes, data.length);
                      }
                  } else {
                      out.error = "non-HTTP response received";
                  }
                  if (*deliver_fn) {
                      (*deliver_fn)(std::move(out));
                  }
              }];

        __weak NSURLSessionDataTask *weakTask = task;
        cancel->setAbort([weakTask]() {
            NSURLSessionDataTask *strongTask = weakTask;
            if (strongTask != nil) {
                [strongTask cancel];
            }
        });

        [task resume];
    }
}

} // namespace vernon::net::detail

#endif
